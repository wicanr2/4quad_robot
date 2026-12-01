//! 動作排程：佇列、執行、隨時停止。
//!
//! 控制迴圈每一格呼叫 `tick(now_ms)` 取得 8 個關節的目標角度。指令只改排程器的狀態，
//! 不會卡住呼叫端，所以 stop 在下一格就生效。
//!
//! 每個動作開始時先用 `BLEND_MS` 從目前姿勢平滑移到動作的起始姿勢；原廠程式直接跳過去，
//! 8 顆舵機同時全速轉動，電流尖峰大。stop 時用 `STOP_MS` 平滑回到站姿。

use std::collections::VecDeque;

use crate::gait::{self, Keyframe, Oscillation};
use crate::{Pose, HOME, JOINTS};

/// 一個動作最多幾個步態週期
pub const MAX_STEPS: u8 = 10;
/// 佇列最多幾個動作
pub const QUEUE_MAX: usize = 4;
/// 動作開始前從目前姿勢接到起始姿勢的時間
pub const BLEND_MS: u32 = 250;
/// 爬行步態開始前的接續時間。往前接往後時四隻腳要換到前後相反的位置，0.25 秒跟不上轉速上限（實測落後 48.6 度）
pub const CREEP_BLEND_MS: u32 = 800;
/// stop 後回到站姿的時間
pub const STOP_MS: u32 = 500;
/// 速度倍率範圍：1 為原廠速度，0.25 為四分之一速
pub const SPEED_MIN: f32 = 0.25;
pub const SPEED_MAX: f32 = 1.0;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Action {
    Forward,
    Backward,
    TurnLeft,
    TurnRight,
    Dance,
    FrontBack,
    Moonwalk,
    UpDown,
    PushUp,
    WaveHand,
    Hide,
    Hello,
    Scared,
    Home,
    /// 逆運動學爬行步態
    Walk,
    WalkBack,
    /// 站好不動，每步 4 秒
    Hold,
}

impl Action {
    pub const ALL: [Action; 17] = [
        Action::Forward,
        Action::Backward,
        Action::TurnLeft,
        Action::TurnRight,
        Action::Dance,
        Action::FrontBack,
        Action::Moonwalk,
        Action::UpDown,
        Action::PushUp,
        Action::WaveHand,
        Action::Hide,
        Action::Hello,
        Action::Scared,
        Action::Home,
        Action::Walk,
        Action::WalkBack,
        Action::Hold,
    ];

    pub fn name(self) -> &'static str {
        match self {
            Action::Forward => "forward",
            Action::Backward => "backward",
            Action::TurnLeft => "turn_left",
            Action::TurnRight => "turn_right",
            Action::Dance => "dance",
            Action::FrontBack => "front_back",
            Action::Moonwalk => "moonwalk",
            Action::UpDown => "up_down",
            Action::PushUp => "push_up",
            Action::WaveHand => "wave_hand",
            Action::Hide => "hide",
            Action::Hello => "hello",
            Action::Scared => "scared",
            Action::Home => "home",
            Action::Walk => "walk",
            Action::WalkBack => "walk_back",
            Action::Hold => "hold",
        }
    }

    pub fn from_name(s: &str) -> Option<Action> {
        Action::ALL.into_iter().find(|a| a.name() == s)
    }

    /// hello、scared、home 是固定的關鍵影格，不吃 steps
    pub fn takes_steps(self) -> bool {
        !matches!(self, Action::Hello | Action::Scared | Action::Home)
    }

    fn program(self) -> Program {
        match self {
            Action::Forward => Program::Osc(gait::FORWARD),
            Action::Backward => Program::Osc(gait::BACKWARD),
            Action::TurnLeft => Program::Osc(gait::TURN_LEFT),
            Action::TurnRight => Program::Osc(gait::TURN_RIGHT),
            Action::Dance => Program::Osc(gait::DANCE),
            Action::FrontBack => Program::Osc(gait::FRONT_BACK),
            Action::Moonwalk => Program::Osc(gait::MOONWALK),
            Action::UpDown => Program::Osc(gait::UP_DOWN),
            Action::PushUp => Program::Osc(gait::PUSH_UP),
            Action::WaveHand => Program::Osc(gait::WAVE_HAND),
            Action::Hide => Program::Osc(gait::HIDE),
            Action::Hello => Program::Frames(gait::HELLO),
            Action::Scared => Program::Frames(gait::SCARED),
            Action::Home => Program::Frames(gait::HOME_FRAMES),
            Action::Walk => Program::Creep(gait::WALK),
            Action::WalkBack => Program::Creep(gait::WALK_BACK),
            Action::Hold => Program::Osc(gait::HOLD),
        }
    }
}

enum Program {
    Osc(Oscillation),
    Frames(&'static [Keyframe]),
    Creep(gait::Creep),
}

#[derive(Clone, Copy, Debug)]
enum Segment {
    Lerp { from: Pose, to: Pose, ms: u32 },
    Osc { g: Oscillation, ms: u32 },
    Creep { g: gait::Creep, ms: u32 },
}

impl Segment {
    fn ms(&self) -> u32 {
        match *self {
            Segment::Lerp { ms, .. } | Segment::Osc { ms, .. } | Segment::Creep { ms, .. } => ms,
        }
    }

    fn pose_at(&self, t: u64) -> Pose {
        match *self {
            Segment::Lerp { from, to, ms } => {
                let k = if ms == 0 { 1.0 } else { (t as f32 / ms as f32).min(1.0) };
                if k >= 1.0 {
                    return to;
                }
                let mut p = from;
                for i in 0..JOINTS {
                    p[i] += (to[i] - from[i]) * k;
                }
                p
            }
            Segment::Osc { g, ms } => g.pose_at(t.min(ms as u64)),
            Segment::Creep { g, ms } => g.pose_at(t.min(ms as u64)),
        }
    }
}

struct Running {
    action: Action,
    segs: Vec<Segment>,
    idx: usize,
    seg_start: u64,
}

#[derive(Debug, PartialEq, Eq)]
pub enum EnqueueError {
    QueueFull,
    BadSteps,
}

#[derive(Debug, PartialEq, Eq)]
pub struct Busy;

/// 動作排程。內部用「動作時間」推進：真實經過的時間乘上速度倍率，
/// 改速度不會讓正在做的動作跳格。
pub struct Scheduler {
    queue: VecDeque<(Action, u8)>,
    running: Option<Running>,
    pose: Pose,
    done: u32,
    speed: f32,
    vclock: f64,
    last_real: Option<u64>,
}

impl Default for Scheduler {
    fn default() -> Self {
        Self::new()
    }
}

impl Scheduler {
    pub fn new() -> Self {
        Self {
            queue: VecDeque::new(),
            running: None,
            pose: HOME,
            done: 0,
            speed: SPEED_MAX,
            vclock: 0.0,
            last_real: None,
        }
    }

    pub fn speed(&self) -> f32 {
        self.speed
    }

    /// 設定速度倍率，超出範圍時限制在 [SPEED_MIN, SPEED_MAX]
    pub fn set_speed(&mut self, speed: f32) {
        self.speed = if speed.is_finite() { speed.clamp(SPEED_MIN, SPEED_MAX) } else { SPEED_MAX };
    }

    /// 真實時間 now 推進到動作時間
    fn advance(&mut self, now: u64) -> u64 {
        if let Some(last) = self.last_real {
            self.vclock += now.saturating_sub(last) as f64 * self.speed as f64;
        }
        self.last_real = Some(now);
        self.vclock as u64
    }

    /// 最近一次 tick 算出的姿勢
    pub fn pose(&self) -> Pose {
        self.pose
    }

    pub fn busy(&self) -> bool {
        self.running.is_some()
    }

    pub fn current(&self) -> Option<Action> {
        self.running.as_ref().map(|r| r.action)
    }

    pub fn queued(&self) -> Vec<Action> {
        self.queue.iter().map(|(a, _)| *a).collect()
    }

    /// 做完或被停下的動作數
    pub fn done(&self) -> u32 {
        self.done
    }

    /// 排進佇列，回傳在佇列中的位置（1 起算）
    pub fn enqueue(&mut self, action: Action, steps: u8) -> Result<usize, EnqueueError> {
        if !(1..=MAX_STEPS).contains(&steps) {
            return Err(EnqueueError::BadSteps);
        }
        if self.queue.len() >= QUEUE_MAX {
            return Err(EnqueueError::QueueFull);
        }
        self.queue.push_back((action, steps));
        Ok(self.queue.len())
    }

    /// 清空佇列；正在做的動作改成平滑回站姿。回傳被停下的動作與被清掉的佇列。
    pub fn stop(&mut self, now: u64) -> (Option<Action>, Vec<Action>) {
        let now = self.advance(now);
        let dropped = self.queued();
        self.queue.clear();
        let pose = self.pose;
        let stopped = self.running.as_mut().map(|r| {
            r.segs = vec![Segment::Lerp { from: pose, to: HOME, ms: STOP_MS }];
            r.idx = 0;
            r.seg_start = now;
            r.action
        });
        (stopped, dropped)
    }

    /// 校正用：閒置時直接設定單一關節角度
    pub fn set_joint(&mut self, joint: usize, deg: f32) -> Result<(), Busy> {
        if self.busy() {
            return Err(Busy);
        }
        self.pose[joint] = deg.clamp(0.0, 180.0);
        Ok(())
    }

    fn start(&mut self, action: Action, steps: u8, now: u64) {
        let from = self.pose;
        let segs = match action.program() {
            Program::Osc(g) => vec![
                Segment::Lerp { from, to: g.pose_at(0), ms: BLEND_MS },
                Segment::Osc { g, ms: g.period_ms * steps as u32 },
            ],
            Program::Creep(g) => vec![
                Segment::Lerp { from, to: g.pose_at(0), ms: CREEP_BLEND_MS },
                Segment::Creep { g, ms: g.period_ms * steps as u32 },
            ],
            Program::Frames(frames) => {
                let mut prev = from;
                frames
                    .iter()
                    .map(|k| {
                        let s = Segment::Lerp { from: prev, to: k.pose, ms: k.ms };
                        prev = k.pose;
                        s
                    })
                    .collect()
            }
        };
        self.running = Some(Running { action, segs, idx: 0, seg_start: now });
    }

    /// 推進到真實時間 now（ms），回傳目標姿勢
    pub fn tick(&mut self, now: u64) -> Pose {
        let now = self.advance(now);
        loop {
            if self.running.is_none() {
                match self.queue.pop_front() {
                    Some((a, steps)) => self.start(a, steps, now),
                    None => return self.pose,
                }
            }
            let r = self.running.as_mut().expect("running");
            let seg = r.segs[r.idx];
            let elapsed = now.saturating_sub(r.seg_start);
            if elapsed < seg.ms() as u64 {
                self.pose = seg.pose_at(elapsed);
                return self.pose;
            }
            self.pose = seg.pose_at(seg.ms() as u64);
            r.seg_start += seg.ms() as u64;
            r.idx += 1;
            if r.idx == r.segs.len() {
                self.running = None;
                self.done += 1;
            }
        }
    }
}

/// 轉速限制：每個關節一格最多變化 max_step 度
pub fn slew(prev: &Pose, target: &Pose, max_step: f32) -> Pose {
    let mut out = *prev;
    for i in 0..JOINTS {
        let d = target[i] - prev[i];
        out[i] = if d.abs() <= max_step { target[i] } else { prev[i] + max_step.copysign(d) };
    }
    out
}

/// 轉速限制加上總量上限：每個關節一格最多變化 max_step 度；
/// 8 個關節的變化量總和超過 max_total 時，全部等比例縮小，關節之間的相對動作不變。
/// 多顆舵機同時轉動時電流疊加，總量上限用來壓低電源的尖峰負載。
pub fn slew_budget(prev: &Pose, target: &Pose, max_step: f32, max_total: f32) -> Pose {
    let limited = slew(prev, target, max_step);
    let total: f32 = (0..JOINTS).map(|i| (limited[i] - prev[i]).abs()).sum();
    if total <= max_total || total == 0.0 {
        return limited;
    }
    let k = max_total / total;
    let mut out = *prev;
    for i in 0..JOINTS {
        out[i] = prev[i] + (limited[i] - prev[i]) * k;
    }
    out
}

/// 限制同時轉動的關節數：next 相對 prev 有變化的關節超過 n 個時，只讓離目標（target）最遠的 n 個前進，
/// 其餘維持 prev。離目標越遠的越先動，落後的關節不會一直輪不到。n >= JOINTS 時原樣回傳 next。
pub fn limit_moving(prev: &Pose, next: &Pose, target: &Pose, n: usize) -> Pose {
    if n >= JOINTS {
        return *next;
    }
    let mut moving: Vec<usize> = (0..JOINTS).filter(|&i| (next[i] - prev[i]).abs() > 1e-4).collect();
    if moving.len() <= n {
        return *next;
    }
    moving.sort_by(|&a, &b| {
        let ea = (target[a] - prev[a]).abs();
        let eb = (target[b] - prev[b]).abs();
        eb.partial_cmp(&ea).unwrap_or(core::cmp::Ordering::Equal).then(a.cmp(&b))
    });
    let mut out = *prev;
    for &i in moving.iter().take(n) {
        out[i] = next[i];
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    fn run_until_idle(s: &mut Scheduler, from: u64, step: u64) -> u64 {
        let mut t = from;
        while s.busy() || !s.queued().is_empty() {
            t += step;
            s.tick(t);
            assert!(t < from + 60_000, "沒有結束");
        }
        t
    }

    #[test]
    fn names_round_trip() {
        for a in Action::ALL {
            assert_eq!(Action::from_name(a.name()), Some(a));
        }
        assert_eq!(Action::from_name("fly"), None);
        assert_eq!(Action::from_name("omni_walk"), None);
    }

    #[test]
    fn enqueue_limits() {
        let mut s = Scheduler::new();
        assert_eq!(s.enqueue(Action::Forward, 0), Err(EnqueueError::BadSteps));
        assert_eq!(s.enqueue(Action::Forward, MAX_STEPS + 1), Err(EnqueueError::BadSteps));
        for n in 1..=QUEUE_MAX {
            assert_eq!(s.enqueue(Action::Forward, 1), Ok(n));
        }
        assert_eq!(s.enqueue(Action::Forward, 1), Err(EnqueueError::QueueFull));
    }

    #[test]
    fn forward_duration_and_done() {
        let mut s = Scheduler::new();
        s.enqueue(Action::Forward, 2).unwrap();
        s.tick(0);
        assert!(s.busy());
        assert_eq!(s.tick(0), HOME, "第一格接在目前姿勢上");
        s.tick(BLEND_MS as u64 + 1600 - 1);
        assert!(s.busy());
        s.tick(BLEND_MS as u64 + 1600);
        assert!(!s.busy());
        assert_eq!(s.done(), 1);
    }

    #[test]
    fn blend_reaches_gait_start() {
        let mut s = Scheduler::new();
        s.enqueue(Action::Dance, 1).unwrap();
        s.tick(0);
        let p = s.tick(BLEND_MS as u64);
        let want = gait::DANCE.pose_at(0);
        for i in 0..JOINTS {
            assert!((p[i] - want[i]).abs() < 1e-3);
        }
    }

    #[test]
    fn stop_takes_effect_next_tick_and_returns_home() {
        let mut s = Scheduler::new();
        s.enqueue(Action::Dance, 4).unwrap();
        s.enqueue(Action::Hello, 1).unwrap();
        s.tick(0);
        let before = s.tick(1500);
        let (stopped, dropped) = s.stop(1500);
        assert_eq!(stopped, Some(Action::Dance));
        assert_eq!(dropped, vec![Action::Hello]);
        // 下一格就開始往站姿移動，不再沿著舞步
        let p = s.tick(1520);
        let dance_next = gait::DANCE.pose_at(1520 - BLEND_MS as u64);
        let toward_home = (0..JOINTS).all(|i| (p[i] - 90.0).abs() <= (before[i] - 90.0).abs() + 1e-3);
        assert!(toward_home);
        assert!((0..JOINTS).any(|i| (p[i] - dance_next[i]).abs() > 0.5));
        let end = run_until_idle(&mut s, 1520, 20);
        assert!(end <= 1500 + STOP_MS as u64 + 20);
        assert_eq!(s.pose(), HOME);
        assert_eq!(s.done(), 1);
    }

    #[test]
    fn stop_when_idle_clears_queue_only() {
        let mut s = Scheduler::new();
        s.enqueue(Action::Forward, 1).unwrap();
        assert_eq!(s.stop(0), (None, vec![Action::Forward]));
        assert!(!s.busy());
        s.tick(10);
        assert!(!s.busy());
    }

    #[test]
    fn queue_runs_back_to_back() {
        let mut s = Scheduler::new();
        s.enqueue(Action::Forward, 1).unwrap();
        s.enqueue(Action::TurnLeft, 1).unwrap();
        s.tick(0);
        let end = run_until_idle(&mut s, 0, 10);
        assert_eq!(s.done(), 2);
        let expected = 2 * BLEND_MS as u64 + 800 + 1000;
        assert!(end >= expected && end < expected + 10, "end={end}");
    }

    #[test]
    fn hello_ends_at_home() {
        let mut s = Scheduler::new();
        s.set_joint(0, 120.0).unwrap();
        s.enqueue(Action::Hello, 1).unwrap();
        s.tick(0);
        let end = run_until_idle(&mut s, 0, 20);
        assert_eq!(end, 2000);
        assert_eq!(s.pose(), HOME);
    }

    #[test]
    fn set_joint_rejected_while_busy() {
        let mut s = Scheduler::new();
        s.enqueue(Action::Home, 1).unwrap();
        s.tick(0);
        assert_eq!(s.set_joint(0, 100.0), Err(Busy));
    }

    #[test]
    fn half_speed_doubles_duration() {
        let mut s = Scheduler::new();
        s.set_speed(0.5);
        s.enqueue(Action::Forward, 1).unwrap();
        s.tick(0);
        let end = run_until_idle(&mut s, 0, 10);
        assert_eq!(end, 2 * (BLEND_MS as u64 + 800));
    }

    #[test]
    fn speed_change_mid_action_does_not_jump() {
        let mut s = Scheduler::new();
        s.enqueue(Action::Dance, 2).unwrap();
        s.tick(0);
        let a = s.tick(1000);
        s.set_speed(0.25);
        let b = s.tick(1000);
        assert_eq!(a, b, "同一時刻改速度，姿勢不變");
        s.tick(1020);
        assert!(s.busy());
    }

    #[test]
    fn speed_is_clamped() {
        let mut s = Scheduler::new();
        s.set_speed(0.01);
        assert_eq!(s.speed(), SPEED_MIN);
        s.set_speed(5.0);
        assert_eq!(s.speed(), SPEED_MAX);
        s.set_speed(f32::NAN);
        assert_eq!(s.speed(), SPEED_MAX);
    }

    #[test]
    fn slew_limits_each_joint() {
        let prev = HOME;
        let mut target = HOME;
        target[0] = 130.0;
        target[1] = 88.0;
        target[2] = 40.0;
        let out = slew(&prev, &target, 4.8);
        assert_eq!(out[0], 94.8);
        assert_eq!(out[1], 88.0);
        assert_eq!(out[2], 85.2);
        assert_eq!(out[3], 90.0);
    }

    #[test]
    fn slew_budget_scales_all_joints_together() {
        let prev = HOME;
        let target = [100.0, 80.0, 95.0, 90.0, 90.0, 90.0, 90.0, 90.0];
        // 每顆限 8 度：變化 10 先被壓成 8，加上 -8、5，總和 21；總量限 10.5 時全部減半
        let out = slew_budget(&prev, &target, 8.0, 10.5);
        assert!((out[0] - 94.0).abs() < 1e-4);
        assert!((out[1] - 86.0).abs() < 1e-4);
        assert!((out[2] - 92.5).abs() < 1e-4);
        assert_eq!(out[3], 90.0);
        // 總量足夠時與 slew 相同
        assert_eq!(slew_budget(&prev, &target, 8.0, 100.0), slew(&prev, &target, 8.0));
        // 已到目標時不動
        assert_eq!(slew_budget(&target, &target, 8.0, 1.0), target);
    }

    #[test]
    fn slew_budget_converges() {
        let mut out = HOME;
        let target = [40.0, 140.0, 40.0, 140.0, 40.0, 140.0, 40.0, 140.0];
        for _ in 0..200 {
            out = slew_budget(&out, &target, 4.8, 10.0);
        }
        assert_eq!(out, target);
    }

    #[test]
    fn walk_then_walk_back_blend_within_slew_limit() {
        // 接續段每 20 ms 的變化不超過 240 度/秒（4.8 度）
        let mut s = Scheduler::new();
        s.enqueue(Action::Walk, 1).unwrap();
        s.enqueue(Action::WalkBack, 1).unwrap();
        s.tick(0);
        let mut t = 0;
        let mut prev = s.tick(0);
        let mut max_step = 0.0f32;
        while s.busy() || !s.queued().is_empty() {
            t += 20;
            let p = s.tick(t);
            for i in 0..JOINTS {
                max_step = max_step.max((p[i] - prev[i]).abs());
            }
            prev = p;
        }
        assert!(max_step <= 4.8, "max step {max_step}");
        assert_eq!(s.done(), 2);
    }

    #[test]
    fn hold_stays_home_for_steps() {
        let mut s = Scheduler::new();
        s.enqueue(Action::Hold, 3).unwrap();
        let mut t = 0;
        while t <= BLEND_MS as u64 + 3 * 4000 - 20 {
            assert_eq!(s.tick(t), HOME, "t={t}");
            t += 20;
        }
        assert!(s.busy());
        s.tick(BLEND_MS as u64 + 3 * 4000 + 20);
        assert!(!s.busy());
        assert_eq!(s.done(), 1);
    }

    #[test]
    fn limit_moving_keeps_farthest() {
        let prev = HOME;
        let target = [130.0, 95.0, 60.0, 90.0, 92.0, 90.0, 140.0, 90.0];
        let next = slew(&prev, &target, 4.8);
        let out = limit_moving(&prev, &next, &target, 2);
        // 離目標最遠的是 index 6（50 度）與 index 0（40 度）
        assert_eq!(out[6], next[6]);
        assert_eq!(out[0], next[0]);
        for i in [1, 2, 3, 4, 5, 7] {
            assert_eq!(out[i], prev[i], "index {i}");
        }
        assert_eq!(limit_moving(&prev, &next, &target, 8), next);
        // 這一格在動的是 0、1、2、4、6 五顆；上限 4 時擋掉離目標最近的 index 4（差 2 度）
        assert_eq!(limit_moving(&prev, &next, &target, 4), {
            let mut e = next;
            e[4] = prev[4];
            e
        });
    }

    #[test]
    fn limit_moving_converges() {
        let target = [40.0, 140.0, 40.0, 140.0, 40.0, 140.0, 40.0, 140.0];
        let mut out = HOME;
        for _ in 0..300 {
            let next = slew(&out, &target, 4.8);
            out = limit_moving(&out, &next, &target, 2);
        }
        assert_eq!(out, target);
    }

    #[test]
    fn coarse_ticks_do_not_skip_queued_actions() {
        // 控制迴圈被延誤時，做完的動作要結算，排在後面的動作從現在開始做，不能直接跳過
        let mut s = Scheduler::new();
        s.enqueue(Action::Home, 1).unwrap();
        s.enqueue(Action::Home, 1).unwrap();
        s.tick(0);
        s.tick(5_000);
        assert_eq!(s.done(), 1);
        assert_eq!(s.current(), Some(Action::Home));
        s.tick(5_000 + STOP_MS as u64);
        assert_eq!(s.done(), 2);
        assert!(!s.busy());
    }
}
