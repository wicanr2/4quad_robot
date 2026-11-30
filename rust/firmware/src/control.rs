//! 共用狀態、指令處理、20 ms 控制迴圈。

use std::{
    sync::{Arc, Mutex},
    thread,
    time::{Duration, Instant},
};

use anyhow::Result;
use esp_idf_svc::sys;
use quad_core::{
    motion::{slew_budget, EnqueueError, Scheduler},
    protocol::{error, parse_line, with_id, Command},
    servo::Calibration,
    Pose, HOME, JOINTS,
};
use serde_json::{json, Value};

use crate::servo::Servos;

/// 控制迴圈週期，與舵機 PWM 週期相同
pub const PERIOD: Duration = Duration::from_millis(20);
/// 避免 8 顆舵機同時起動：逐顆接上的間隔。剛接上的舵機會從垂下的角度全速轉到目標角度，
/// 這一步無法限速（不知道實際位置），間隔要夠讓前一顆轉完
pub const ATTACH_GAP: Duration = Duration::from_millis(300);
/// 每顆舵機的轉速上限預設值（度/秒）。原廠步態最快的關節約 190 度/秒（front_back），不受影響；
/// 平滑接續、stop、單顆指令這類突然的跳動會被限制，降低電流尖峰。可用 mode 的 slew 調整
pub const DEFAULT_SLEW_DEG_PER_S: f32 = 240.0;
/// 8 顆轉速總和上限預設值（度/秒），可用 mode 的 budget 調整。4000 等於不限制
pub const DEFAULT_BUDGET_DEG_PER_S: f32 = 4000.0;

pub struct State {
    pub sched: Scheduler,
    pub calib: Calibration,
    pub dry_run: bool,
    /// 收過動作或單顆舵機指令後為 true，舵機開始出力並保持
    pub engaged: bool,
    pub attached: usize,
    pub errors: u32,
    pub ip: Option<String>,
    pub reset_reason: &'static str,
    pub max_loop_us: u32,
    pub slew_dps: f32,
    pub budget_dps: f32,
    /// 上次讀 status 以來，輸出落後排程目標的最大角度（度）
    pub max_lag_deg: f32,
}

pub type Shared = Arc<Mutex<State>>;

pub fn new_state(reset_reason: &'static str) -> Shared {
    Arc::new(Mutex::new(State {
        sched: Scheduler::new(),
        calib: Calibration::default(),
        dry_run: false,
        engaged: false,
        attached: 0,
        errors: 0,
        ip: None,
        reset_reason,
        max_loop_us: 0,
        slew_dps: DEFAULT_SLEW_DEG_PER_S,
        budget_dps: DEFAULT_BUDGET_DEG_PER_S,
        max_lag_deg: 0.0,
    }))
}

pub fn now_ms() -> u64 {
    (unsafe { sys::esp_timer_get_time() } / 1000) as u64
}

fn rssi() -> Option<i8> {
    let mut info = sys::wifi_ap_record_t::default();
    (unsafe { sys::esp_wifi_sta_get_ap_info(&mut info) } == sys::ESP_OK).then_some(info.rssi)
}

impl State {
    fn status(&mut self) -> Value {
        let lag = core::mem::take(&mut self.max_lag_deg);
        let mut v = json!({
            "ok": true,
            "fw": concat!("quad-fw ", env!("CARGO_PKG_VERSION")),
            "busy": self.sched.busy(),
            "current": self.sched.current().map(|a| a.name()),
            "queue": self.sched.queued().iter().map(|a| a.name()).collect::<Vec<_>>(),
            "done": self.sched.done(),
            "errors": self.errors,
            "uptime_ms": now_ms(),
            "dry_run": self.dry_run,
            "speed": self.sched.speed(),
            "slew": self.slew_dps,
            "budget": self.budget_dps,
            "max_lag_deg": (lag * 10.0).round() / 10.0,
            "attached": self.attached,
            "reset_reason": self.reset_reason,
            "free_heap": unsafe { sys::esp_get_free_heap_size() },
            "max_loop_us": self.max_loop_us,
        });
        if let Some(ip) = &self.ip {
            v["ip"] = json!(ip);
            if let Some(r) = rssi() {
                v["rssi"] = json!(r);
            }
        }
        v
    }
}

pub fn handle(st: &Shared, cmd: Command) -> Value {
    let mut s = st.lock().unwrap();
    match cmd {
        Command::Ping | Command::Auth { .. } => json!({ "ok": true }),
        Command::Status => s.status(),
        Command::Action { action, steps } => match s.sched.enqueue(action, steps) {
            Ok(pos) => {
                s.engaged = true;
                json!({ "ok": true, "queued": action.name(), "steps": steps, "position": pos })
            }
            Err(EnqueueError::QueueFull) => error("queue full"),
            Err(EnqueueError::BadSteps) => error("steps must be 1..6"),
        },
        Command::Stop => {
            let (stopped, dropped) = s.sched.stop(now_ms());
            json!({
                "ok": true,
                "stopping": stopped.map(|a| a.name()),
                "dropped": dropped.iter().map(|a| a.name()).collect::<Vec<_>>(),
            })
        }
        Command::Servo { index, deg } => match s.sched.set_joint(index, deg as f32) {
            Ok(()) => {
                s.engaged = true;
                json!({ "ok": true, "index": index, "deg": deg, "dry_run": s.dry_run })
            }
            Err(_) => error("busy"),
        },
        Command::Mode { dry_run, speed, slew, budget } => {
            if let Some(d) = dry_run {
                if s.sched.busy() && d != s.dry_run {
                    return error("busy");
                }
                s.dry_run = d;
            }
            if let Some(v) = speed {
                s.sched.set_speed(v);
            }
            if let Some(v) = slew {
                s.slew_dps = v;
            }
            if let Some(v) = budget {
                s.budget_dps = v;
            }
            json!({
                "ok": true,
                "dry_run": s.dry_run,
                "speed": s.sched.speed(),
                "slew": s.slew_dps,
                "budget": s.budget_dps,
            })
        }
    }
}

/// 一行指令 → 一行回應（USB 與 TCP 共用）
pub fn handle_line(st: &Shared, line: &str) -> Value {
    let p = parse_line(line);
    let r = match p.cmd {
        Ok(c) => handle(st, c),
        Err(e) => e,
    };
    with_id(r, &p.id)
}

pub fn spawn(st: Shared, mut servos: Servos) -> Result<()> {
    thread::Builder::new().name("control".into()).stack_size(6 * 1024).spawn(move || {
        let mut next = Instant::now();
        let mut last_attach = Instant::now() - ATTACH_GAP;
        // 實際送給舵機的姿勢：排程器的目標姿勢經過轉速限制
        let mut out: Pose = HOME;
        // 診斷：每 10 秒印一次迭代數、最長迭代、最長單次 PWM 寫入、實際睡眠總時間
        let mut diag_t = Instant::now();
        let (mut d_iter, mut d_max_iter, mut d_max_write, mut d_slept) = (0u32, 0u32, 0u32, 0u64);
        loop {
            let t0 = Instant::now();
            d_iter += 1;
            let (pose, calib, dry, engaged, max_step, max_total) = {
                let mut s = st.lock().unwrap();
                let ready = s.dry_run || servos.attached() == JOINTS;
                // 舵機還沒全部接上前不推進排程，動作等全部接上才開始
                let target = if ready || !s.engaged { s.sched.tick(now_ms()) } else { s.sched.pose() };
                s.attached = servos.attached();
                let dt = PERIOD.as_secs_f32();
                (target, s.calib, s.dry_run, s.engaged, s.slew_dps * dt, s.budget_dps * dt)
            };
            // 舵機還沒出力時，輸出直接跟著目標，接上時從目標角度開始
            out = if engaged && !dry { slew_budget(&out, &pose, max_step, max_total) } else { pose };
            let lag = (0..JOINTS).map(|j| (pose[j] - out[j]).abs()).fold(0.0f32, f32::max);
            let pose = out;
            if !dry && engaged {
                let mut err = false;
                for j in 0..JOINTS {
                    if servos.is_on(j) {
                        let tw = Instant::now();
                        err |= servos.write(j, calib.pulse_us(j, pose[j])).is_err();
                        d_max_write = d_max_write.max(tw.elapsed().as_micros() as u32);
                    }
                }
                if servos.attached() < JOINTS && last_attach.elapsed() >= ATTACH_GAP {
                    let j = (0..JOINTS).find(|j| !servos.is_on(*j)).unwrap();
                    err |= servos.write(j, calib.pulse_us(j, pose[j])).is_err();
                    last_attach = Instant::now();
                    log::info!("servo {} attached", j);
                }
                if err {
                    st.lock().unwrap().errors += 1;
                }
            }
            let used = t0.elapsed().as_micros() as u32;
            {
                let mut s = st.lock().unwrap();
                s.max_loop_us = s.max_loop_us.max(used);
                s.max_lag_deg = s.max_lag_deg.max(lag);
            }
            d_max_iter = d_max_iter.max(used);
            next += PERIOD;
            let now = Instant::now();
            if next > now {
                let ts = Instant::now();
                thread::sleep(next - now);
                d_slept += ts.elapsed().as_micros() as u64;
            } else {
                next = now;
            }
            if diag_t.elapsed() >= Duration::from_secs(10) {
                log::info!(
                    "diag iters={} max_iter_us={} max_write_us={} slept_ms={} attached={}",
                    d_iter, d_max_iter, d_max_write, d_slept / 1000, servos.attached()
                );
                diag_t = Instant::now();
                (d_iter, d_max_iter, d_max_write, d_slept) = (0, 0, 0, 0);
            }
        }
    })?;
    Ok(())
}
