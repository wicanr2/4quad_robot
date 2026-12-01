//! 共用狀態、指令處理、20 ms 控制迴圈。

use std::{
    sync::{Arc, Mutex},
    thread,
    time::{Duration, Instant},
};

use anyhow::Result;
use esp_idf_svc::{
    nvs::{EspNvs, NvsDefault},
    sys,
};
use quad_core::{
    motion::{limit_moving, select_driven, slew_budget, Action, EnqueueError, Scheduler, DRIVE_AGE_GAIN},
    protocol::{error, parse_line, with_id, Command},
    kinematics,
    servo::Calibration,
    settings::{self, AutorunGait, Settings},
    Pose, HOME, JOINTS,
};
use serde_json::{json, Value};

use crate::servo::Servos;

/// 控制迴圈週期，與舵機 PWM 週期相同
pub const PERIOD: Duration = Duration::from_millis(20);
/// 避免 8 顆舵機同時起動：逐顆接上的間隔。剛接上的舵機會從垂下的角度全速轉到目標角度，
/// 這一步無法限速（不知道實際位置），間隔要夠讓前一顆轉完。
/// 0.11.0 從 300 ms 改 800 ms：電源較弱時 brownout 多發生在逐顆接上的階段（docs/05 V19）
pub const ATTACH_GAP: Duration = Duration::from_millis(800);
/// 動態輪流（max_driven < 啟用顆數）重新挑選的間隔。要大於兩個 PWM 週期（40 ms 週期時 80 ms），
/// 同一通道才不會在寫入間隔內又被切換
pub const ROTATE_GAP: Duration = Duration::from_millis(120);
/// 每次輪流最多讓幾顆原本沒出力的舵機恢復出力，與換上所需的分數差（度）
const ROTATE_MAX_NEW: usize = 2;
const ROTATE_MARGIN_DEG: f32 = 2.0;
/// 每顆舵機的轉速上限預設值（度/秒）。原廠步態最快的關節約 190 度/秒（front_back），不受影響；
/// 平滑接續、stop、單顆指令這類突然的跳動會被限制，降低電流尖峰。可用 mode 的 slew 調整
pub const DEFAULT_SLEW_DEG_PER_S: f32 = 240.0;
/// 8 顆轉速總和上限預設值（度/秒），可用 mode 的 budget 調整。4000 等於不限制
pub const DEFAULT_BUDGET_DEG_PER_S: f32 = 4000.0;
/// 設定存在 NVS 的 namespace 與 key
pub const NVS_NAMESPACE: &str = "quad";
const NVS_KEY: &str = "mode";
/// 開機次數與 brownout 重開次數，開機時累加，`mode` 的 `clear_counts` 清零
const NVS_BOOTS: &str = "boots";
const NVS_BROWNOUTS: &str = "brownouts";
/// autorun：開機後等這麼久才開始，讓電源穩定、也留時間送 `mode` 關掉它
const AUTORUN_DELAY_MS: u64 = 3000;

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
    /// 8 個 PWM 錯開相位
    pub stagger: bool,
    /// 左右兩組 PWM 錯開半個週期
    pub interleave: bool,
    /// 同時轉動的關節上限
    pub max_moving: u8,
    /// 同一時間最多幾顆有 PWM（動態輪流），8 表示不啟用
    pub max_driven: u8,
    /// 停用的關節：不輸出 PWM，舵機不出力
    pub disabled: [bool; JOINTS],
    /// NVS；開不了就是 None，設定只在這次開機有效
    pub store: Option<EspNvs<NvsDefault>>,
    /// NVS 裡目前存的設定
    pub saved: Settings,
    /// 設定改了、還沒寫進 NVS。控制迴圈在排程器閒置時才寫：寫 flash 會讓控制迴圈停約 22 ms（docs/05）
    pub persist_pending: bool,
    /// 開機後自動來回（存 NVS）
    pub autorun: bool,
    /// 收到 stop 後暫停 autorun，到下次開機或 `mode` 重新設 autorun 為止
    pub autorun_paused: bool,
    /// 這次開機排了幾輪 autorun
    pub autorun_rounds: u32,
    /// autorun 每一輪 walk 與 walk_back 各幾個週期（存 NVS）
    pub autorun_steps: u8,
    /// PWM 週期（ms，存 NVS）
    pub pwm_ms: u8,
    /// autorun 步態（存 NVS）
    pub autorun_gait: AutorunGait,
    /// NVS 累計的開機與 brownout 重開次數（含這次）
    pub boot_count: u32,
    pub brownout_count: u32,
}

pub type Shared = Arc<Mutex<State>>;

pub fn new_state(reset_reason: &'static str, store: Option<EspNvs<NvsDefault>>) -> Shared {
    let mut buf = [0u8; settings::LEN];
    let loaded = store
        .as_ref()
        .and_then(|s| s.get_blob(NVS_KEY, &mut buf).ok().flatten())
        .and_then(Settings::decode);
    match &loaded {
        Some(v) => log::info!("settings: 從 NVS 載入 {v:?}"),
        None => log::info!("settings: 沒有存過，用預設值"),
    }
    let saved = loaded.unwrap_or_default();
    // 開機次數與 brownout 次數：開機時寫一次 NVS，這時舵機還沒接上，控制迴圈也還沒開始
    let (mut boots, mut brownouts) = (0, 0);
    if let Some(nvs) = store.as_ref() {
        boots = nvs.get_u32(NVS_BOOTS).ok().flatten().unwrap_or(0).saturating_add(1);
        brownouts = nvs.get_u32(NVS_BROWNOUTS).ok().flatten().unwrap_or(0);
        if reset_reason == "brownout" {
            brownouts = brownouts.saturating_add(1);
        }
        if nvs.set_u32(NVS_BOOTS, boots).is_err() || nvs.set_u32(NVS_BROWNOUTS, brownouts).is_err() {
            log::warn!("settings: 開機計數寫不進 NVS");
        }
        log::info!("settings: 第 {boots} 次開機，累計 brownout {brownouts} 次");
    }
    let mut st = State {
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
        stagger: false,
        interleave: false,
        max_moving: JOINTS as u8,
        max_driven: JOINTS as u8,
        disabled: [false; JOINTS],
        store,
        saved,
        persist_pending: false,
        autorun: false,
        autorun_paused: false,
        autorun_rounds: 0,
        autorun_steps: settings::AUTORUN_STEPS_DEFAULT,
        pwm_ms: quad_core::servo::PWM_MS_DEFAULT,
        autorun_gait: AutorunGait::Walk,
        boot_count: boots,
        brownout_count: brownouts,
    };
    st.apply(&saved);
    Arc::new(Mutex::new(st))
}

pub fn now_ms() -> u64 {
    (unsafe { sys::esp_timer_get_time() } / 1000) as u64
}

fn rssi() -> Option<i8> {
    let mut info = sys::wifi_ap_record_t::default();
    (unsafe { sys::esp_wifi_sta_get_ap_info(&mut info) } == sys::ESP_OK).then_some(info.rssi)
}

impl State {
    fn apply(&mut self, s: &Settings) {
        self.sched.set_speed(s.speed);
        self.slew_dps = s.slew_dps;
        self.budget_dps = s.budget_dps;
        self.stagger = s.stagger;
        self.interleave = s.interleave;
        self.max_moving = s.max_moving;
        self.max_driven = s.max_driven;
        self.disabled = s.disabled;
        self.autorun = s.autorun;
        self.autorun_steps = s.autorun_steps;
        self.pwm_ms = s.pwm_ms;
        self.autorun_gait = s.autorun_gait;
    }

    fn current(&self) -> Settings {
        Settings {
            disabled: self.disabled,
            stagger: self.stagger,
            interleave: self.interleave,
            max_moving: self.max_moving,
            max_driven: self.max_driven,
            slew_dps: self.slew_dps,
            budget_dps: self.budget_dps,
            speed: self.sched.speed(),
            autorun: self.autorun,
            autorun_steps: self.autorun_steps,
            pwm_ms: self.pwm_ms,
            autorun_gait: self.autorun_gait,
        }
    }

    /// 控制迴圈每格呼叫：autorun 開著、開機已過延遲、排程器閒置時，排一輪 walk、walk_back
    fn autorun_if_idle(&mut self) {
        // 有待存的設定先讓 persist_if_idle 在閒置時寫完，例如剛設的 autorun 本身，否則第一輪中途重開就沒存到
        if !self.autorun || self.autorun_paused || self.persist_pending || now_ms() < AUTORUN_DELAY_MS {
            return;
        }
        if self.sched.busy() || !self.sched.queued().is_empty() {
            return;
        }
        let n = self.autorun_steps;
        let (go, back) = match self.autorun_gait {
            AutorunGait::Walk => (Action::Walk, Action::WalkBack),
            AutorunGait::Forward => (Action::Forward, Action::Backward),
        };
        if self.sched.enqueue(go, n).is_ok() && self.sched.enqueue(back, n).is_ok() {
            self.engaged = true;
            self.autorun_rounds += 1;
        }
    }

    /// mode 指令之後呼叫：設定有變就標成待存，回傳給指令的狀態。不在這裡寫 flash
    fn mark_persist(&mut self) -> &'static str {
        if self.store.is_none() {
            return "unavailable";
        }
        self.persist_pending = self.current() != self.saved;
        if self.persist_pending { "pending" } else { "unchanged" }
    }

    /// 控制迴圈每格呼叫：有待存的設定且排程器閒置（機器人靜止）時寫進 NVS
    fn persist_if_idle(&mut self) {
        if !self.persist_pending || self.sched.busy() || !self.sched.queued().is_empty() {
            return;
        }
        self.persist_pending = false;
        let cur = self.current();
        if cur == self.saved {
            return;
        }
        let Some(store) = self.store.as_ref() else { return };
        match store.set_blob(NVS_KEY, &cur.encode()) {
            Ok(()) => {
                self.saved = cur;
                log::info!("settings: 已存入 NVS {cur:?}");
            }
            Err(e) => {
                self.errors += 1;
                log::warn!("settings: 寫入 NVS 失敗：{e:?}");
            }
        }
    }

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
            "stagger": self.stagger,
            "interleave": self.interleave,
            "max_moving": self.max_moving,
            "max_driven": self.max_driven,
            "disabled": (0..JOINTS).filter(|&j| self.disabled[j]).collect::<Vec<_>>(),
            "attached": self.attached,
            "reset_reason": self.reset_reason,
            "free_heap": unsafe { sys::esp_get_free_heap_size() },
            "max_loop_us": self.max_loop_us,
            "persist_pending": self.persist_pending,
            "autorun": self.autorun,
            "autorun_paused": self.autorun_paused,
            "autorun_rounds": self.autorun_rounds,
            "autorun_steps": self.autorun_steps,
            "pwm_ms": self.pwm_ms,
            "autorun_gait": self.autorun_gait.name(),
            "boot_count": self.boot_count,
            "brownout_count": self.brownout_count,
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
            // autorun 開著時，stop 暫停它到下次開機，否則下一格又會排新的一輪
            s.autorun_paused = s.autorun;
            json!({
                "ok": true,
                "autorun_paused": s.autorun_paused,
                "stopping": stopped.map(|a| a.name()),
                "dropped": dropped.iter().map(|a| a.name()).collect::<Vec<_>>(),
            })
        }
        Command::Stance { z, fwd } => {
            if s.sched.busy() {
                return error("busy");
            }
            let Some(pose) = kinematics::MEASURED.pose(fwd, [z; kinematics::LEGS]) else {
                return error("unreachable");
            };
            for (j, deg) in pose.iter().enumerate() {
                let _ = s.sched.set_joint(j, *deg);
            }
            s.engaged = true;
            let deg: Vec<f32> = pose.iter().map(|d| (d * 10.0).round() / 10.0).collect();
            json!({ "ok": true, "z": z, "fwd": fwd, "deg": deg })
        }
        Command::Servo { index, deg } => match s.sched.set_joint(index, deg as f32) {
            Ok(()) => {
                s.engaged = true;
                json!({ "ok": true, "index": index, "deg": deg, "dry_run": s.dry_run })
            }
            Err(_) => error("busy"),
        },
        Command::Mode { dry_run, speed, slew, budget, stagger, interleave, max_moving, max_driven, disabled, reset, autorun, clear_counts, autorun_steps, pwm_ms, autorun_gait } => {
            if clear_counts {
                // 寫 flash 會讓控制迴圈停頓，動作中不清
                if s.sched.busy() {
                    return error("busy");
                }
                if let Some(nvs) = s.store.as_ref() {
                    if nvs.set_u32(NVS_BOOTS, 0).is_err() || nvs.set_u32(NVS_BROWNOUTS, 0).is_err() {
                        s.errors += 1;
                    }
                }
                s.boot_count = 0;
                s.brownout_count = 0;
            }
            if reset {
                s.apply(&Settings::default());
            }
            if let Some(a) = autorun {
                s.autorun = a;
                s.autorun_paused = false;
            }
            if let Some(n) = autorun_steps {
                s.autorun_steps = n;
            }
            if let Some(ms) = pwm_ms {
                s.pwm_ms = ms;
            }
            if let Some(g) = autorun_gait {
                s.autorun_gait = g;
            }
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
            if let Some(v) = stagger {
                s.stagger = v;
            }
            if let Some(v) = interleave {
                s.interleave = v;
            }
            if let Some(v) = max_moving {
                s.max_moving = v;
            }
            if let Some(v) = max_driven {
                s.max_driven = v;
            }
            if let Some(v) = disabled {
                s.disabled = v;
            }
            json!({
                "ok": true,
                "dry_run": s.dry_run,
                "speed": s.sched.speed(),
                "slew": s.slew_dps,
                "budget": s.budget_dps,
                "stagger": s.stagger,
                "interleave": s.interleave,
                "max_moving": s.max_moving,
                "max_driven": s.max_driven,
                "disabled": (0..JOINTS).filter(|&j| s.disabled[j]).collect::<Vec<_>>(),
                "autorun": s.autorun,
                "autorun_steps": s.autorun_steps,
                "pwm_ms": s.pwm_ms,
                "autorun_gait": s.autorun_gait.name(),
                "persist": s.mark_persist(),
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
        // 動態輪流：每顆最後一次真的寫出去的角度、停止出力的時刻、這一輪要出力的舵機
        let mut sent: Pose = HOME;
        let mut off_since: [Option<Instant>; JOINTS] = [None; JOINTS];
        let mut driven = [false; JOINTS];
        let mut last_rotate = Instant::now() - ROTATE_GAP;
        // 診斷：每 10 秒印一次迭代數、最長迭代、最長單次 PWM 寫入、實際睡眠總時間
        let mut diag_t = Instant::now();
        let (mut d_iter, mut d_max_iter, mut d_max_write, mut d_slept) = (0u32, 0u32, 0u32, 0u64);
        loop {
            let t0 = Instant::now();
            d_iter += 1;
            let (pose, calib, dry, engaged, max_step, max_total, stagger, interleave, max_moving, disabled, pwm_ms, max_driven) = {
                let mut s = st.lock().unwrap();
                let disabled = s.disabled;
                let enabled_n = disabled.iter().filter(|d| !**d).count();
                // 動態輪流時不會 8 顆同時接上，不等全部接上就開始
                let rotating = (s.max_driven as usize) < enabled_n;
                let ready = s.dry_run || rotating || (0..JOINTS).all(|j| disabled[j] || servos.is_on(j));
                // 舵機還沒全部接上前不推進排程，動作等全部接上才開始
                s.autorun_if_idle();
                let target = if ready || !s.engaged { s.sched.tick(now_ms()) } else { s.sched.pose() };
                s.persist_if_idle();
                s.attached = servos.attached();
                let dt = PERIOD.as_secs_f32();
                (
                    target,
                    s.calib,
                    s.dry_run,
                    s.engaged,
                    s.slew_dps * dt,
                    s.budget_dps * dt,
                    s.stagger,
                    s.interleave,
                    s.max_moving as usize,
                    disabled,
                    s.pwm_ms,
                    s.max_driven as usize,
                )
            };
            if pwm_ms != servos.period_ms() && servos.set_period_ms(pwm_ms).is_err() {
                st.lock().unwrap().errors += 1;
            }
            servos.set_layout(stagger, interleave);
            // 舵機還沒出力時，輸出直接跟著目標，接上時從目標角度開始
            out = if engaged && !dry {
                let mut nx = slew_budget(&out, &pose, max_step, max_total);
                // 停用的關節不佔「同時轉動」的名額，之後直接跟著目標，重新啟用時從目標角度接上
                for j in 0..JOINTS {
                    if disabled[j] {
                        nx[j] = out[j];
                    }
                }
                let mut nx = limit_moving(&out, &nx, &pose, max_moving);
                for j in 0..JOINTS {
                    if disabled[j] {
                        nx[j] = pose[j];
                    }
                }
                nx
            } else {
                pose
            };
            let lag = (0..JOINTS).map(|j| (pose[j] - out[j]).abs()).fold(0.0f32, f32::max);
            let pose = out;
            let enabled_n = disabled.iter().filter(|d| !**d).count();
            let rotating = max_driven < enabled_n;
            if !dry && engaged && rotating {
                // 動態輪流：每 ROTATE_GAP 重挑一次要出力的舵機，分數 = 還要轉的角度 + 停止出力的秒數 × DRIVE_AGE_GAIN
                if last_rotate.elapsed() >= ROTATE_GAP {
                    let now = Instant::now();
                    let on_now: [bool; JOINTS] = core::array::from_fn(|j| servos.is_on(j));
                    let score: [f32; JOINTS] = core::array::from_fn(|j| {
                        let age = off_since[j].map_or(if on_now[j] { 0.0 } else { 10.0 }, |t| (now - t).as_secs_f32());
                        (pose[j] - sent[j]).abs() + age * DRIVE_AGE_GAIN
                    });
                    let enabled: [bool; JOINTS] = core::array::from_fn(|j| !disabled[j]);
                    driven = select_driven(&on_now, &score, &enabled, max_driven, ROTATE_MAX_NEW, ROTATE_MARGIN_DEG);
                    last_rotate = now;
                }
                let mut err = false;
                for j in 0..JOINTS {
                    if disabled[j] || !driven[j] {
                        if servos.is_on(j) {
                            match servos.off(j) {
                                Ok(true) => off_since[j] = Some(Instant::now()),
                                Ok(false) => {}
                                Err(_) => err = true,
                            }
                        }
                        continue;
                    }
                    let tw = Instant::now();
                    match servos.write(j, calib.pulse_us(j, pose[j])) {
                        Ok(true) => {
                            sent[j] = pose[j];
                            off_since[j] = None;
                        }
                        Ok(false) => {}
                        Err(_) => err = true,
                    }
                    d_max_write = d_max_write.max(tw.elapsed().as_micros() as u32);
                }
                if err {
                    st.lock().unwrap().errors += 1;
                }
            } else if !dry && engaged {
                let mut err = false;
                for j in 0..JOINTS {
                    if disabled[j] {
                        if servos.is_on(j) {
                            err |= servos.off(j).is_err();
                        }
                        continue;
                    }
                    if servos.is_on(j) {
                        let tw = Instant::now();
                        if let Ok(true) = servos.write(j, calib.pulse_us(j, pose[j])).inspect_err(|_| err = true) {
                            sent[j] = pose[j];
                        }
                        d_max_write = d_max_write.max(tw.elapsed().as_micros() as u32);
                    }
                }
                if last_attach.elapsed() >= ATTACH_GAP {
                    if let Some(j) = (0..JOINTS).find(|&j| !disabled[j] && !servos.is_on(j)) {
                        err |= servos.write(j, calib.pulse_us(j, pose[j])).is_err();
                        last_attach = Instant::now();
                        log::info!("servo {} attached", j);
                    }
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
