//! 指令介面：一行一個 JSON（docs/03-liangliang-relay.md）。
//!
//! 錯誤訊息與暫時版 MicroPython 伺服器（tools/mpy/quadctl.py）相同，亮亮端不必分辨是哪一版。

use serde::Deserialize;
use serde_json::{json, Value};

use crate::kinematics::LEGS;
use crate::motion::{Action, MAX_STEPS, SPEED_MAX, SPEED_MIN};
use crate::servo::PWM_MS_RANGE;
use crate::settings::AutorunGait;
use crate::JOINTS;

/// 沒給 steps 時的預設值
pub const DEFAULT_STEPS: u8 = 2;
/// 一行最長的位元組數
pub const MAX_LINE: usize = 1024;

#[derive(Debug, PartialEq)]
pub enum Command {
    Ping,
    Status,
    Auth { token: String },
    Action { action: Action, steps: u8 },
    Stop,
    Servo { index: usize, deg: i32 },
    /// 逆運動學站姿：四隻腳的腳尖高度 z（mm，抬腿軸平面以下為負）與往前位移 fwd（mm）
    Stance { z: f32, fwd: [f32; LEGS] },
    Mode {
        dry_run: Option<bool>,
        speed: Option<f32>,
        slew: Option<f32>,
        budget: Option<f32>,
        /// 8 個 PWM 錯開相位
        stagger: Option<bool>,
        /// 左右兩組脈衝錯開半個 PWM 週期
        interleave: Option<bool>,
        /// 同時轉動的關節上限 1..8
        max_moving: Option<u8>,
        /// 同一時間最多幾顆有 PWM（動態輪流）
        max_driven: Option<u8>,
        /// 停用的關節（不輸出 PWM，舵機不出力）；空陣列表示全部啟用
        disabled: Option<[bool; JOINTS]>,
        /// 回復預設值（並清掉 NVS 裡存的設定）。同一行的其他欄位在回復之後套用
        reset: bool,
        /// 開機後自動來回（walk 3 個週期、walk_back 3 個週期），存 NVS
        autorun: Option<bool>,
        /// 清除 NVS 裡的開機與 brownout 次數
        clear_counts: bool,
        /// autorun 每一輪 walk 與 walk_back 各幾個週期
        autorun_steps: Option<u8>,
        /// PWM 週期（ms）
        pwm_ms: Option<u8>,
        /// autorun 步態：walk 或 forward
        autorun_gait: Option<AutorunGait>,
    },
}

#[derive(Deserialize)]
struct Raw {
    cmd: Option<Value>,
    id: Option<Value>,
    name: Option<Value>,
    steps: Option<Value>,
    index: Option<Value>,
    deg: Option<Value>,
    token: Option<Value>,
    dry_run: Option<Value>,
    z: Option<Value>,
    fwd: Option<Value>,
    speed: Option<Value>,
    slew: Option<Value>,
    budget: Option<Value>,
    stagger: Option<Value>,
    interleave: Option<Value>,
    max_moving: Option<Value>,
    max_driven: Option<Value>,
    disabled: Option<Value>,
    reset: Option<Value>,
    autorun: Option<Value>,
    clear_counts: Option<Value>,
    autorun_steps: Option<Value>,
    pwm_ms: Option<Value>,
    autorun_gait: Option<Value>,
}

/// 一行解析的結果：請求的 id（回應要原樣帶回）與指令或錯誤回應
pub struct Parsed {
    pub id: Option<Value>,
    pub cmd: Result<Command, Value>,
}

pub fn error(msg: &str) -> Value {
    json!({ "ok": false, "error": msg })
}

/// 回應加上請求的 id
pub fn with_id(mut v: Value, id: &Option<Value>) -> Value {
    if let (Some(id), Some(obj)) = (id, v.as_object_mut()) {
        obj.insert("id".into(), id.clone());
    }
    v
}

/// JSON 整數（不收小數與布林）
fn int(v: &Option<Value>) -> Option<i64> {
    v.as_ref().and_then(Value::as_i64)
}

/// stance 的高度範圍（mm）：腳尖最低到 L2，最高抬到抬腿軸下 20 mm
pub const STANCE_Z_MIN: f32 = -55.0;
pub const STANCE_Z_MAX: f32 = -20.0;
pub const STANCE_Z_DEFAULT: f32 = -55.0;
/// stance 前後位移上限（mm），小於 L1
pub const STANCE_FWD_MAX: f32 = 35.0;

/// 每顆舵機轉速上限的可設範圍（度/秒）
pub const SLEW_RANGE: (f32, f32) = (30.0, 600.0);
/// 8 顆轉速總和上限的可設範圍（度/秒）
pub const BUDGET_RANGE: (f32, f32) = (60.0, 4000.0);

/// 選填的數值欄位：沒給回 None，給了要在範圍內
fn range(v: &Option<Value>, (lo, hi): (f32, f32), msg: &str) -> Result<Option<f32>, Value> {
    match v {
        None => Ok(None),
        Some(v) => match v.as_f64() {
            Some(x) if (lo as f64..=hi as f64).contains(&x) => Ok(Some(x as f32)),
            _ => Err(error(msg)),
        },
    }
}

pub fn action_names() -> Vec<&'static str> {
    let mut v: Vec<_> = Action::ALL.iter().map(|a| a.name()).collect();
    v.sort_unstable();
    v
}

pub fn parse_line(line: &str) -> Parsed {
    if line.len() > MAX_LINE {
        return Parsed { id: None, cmd: Err(error("line too long")) };
    }
    let raw: Raw = match serde_json::from_str::<Value>(line.trim()) {
        Ok(v @ Value::Object(_)) => match serde_json::from_value(v) {
            Ok(r) => r,
            Err(_) => return Parsed { id: None, cmd: Err(error("invalid json")) },
        },
        _ => return Parsed { id: None, cmd: Err(error("invalid json")) },
    };
    let id = raw.id.clone();
    Parsed { id, cmd: to_command(&raw) }
}

fn to_command(r: &Raw) -> Result<Command, Value> {
    let cmd = r.cmd.as_ref().and_then(Value::as_str).unwrap_or("");
    match cmd {
        "ping" => Ok(Command::Ping),
        "status" => Ok(Command::Status),
        "stop" => Ok(Command::Stop),
        "auth" => Ok(Command::Auth {
            token: r.token.as_ref().and_then(Value::as_str).unwrap_or("").to_string(),
        }),
        "action" => {
            let action = r
                .name
                .as_ref()
                .and_then(Value::as_str)
                .and_then(Action::from_name)
                .ok_or_else(|| json!({ "ok": false, "error": "unknown action", "actions": action_names() }))?;
            let steps = match &r.steps {
                None => DEFAULT_STEPS as i64,
                s => int(s).unwrap_or(-1),
            };
            if !(1..=MAX_STEPS as i64).contains(&steps) {
                return Err(error(&format!("steps must be 1..{MAX_STEPS}")));
            }
            Ok(Command::Action { action, steps: steps as u8 })
        }
        "servo" => match (int(&r.index), int(&r.deg)) {
            (Some(i), Some(d)) if (0..JOINTS as i64).contains(&i) => {
                Ok(Command::Servo { index: i as usize, deg: d.clamp(0, 180) as i32 })
            }
            _ => Err(error("need index 0..7 and integer deg")),
        },
        "stance" => {
            let z = match r.z.as_ref().map(Value::as_f64) {
                None => STANCE_Z_DEFAULT,
                Some(Some(z)) if (STANCE_Z_MIN as f64..=STANCE_Z_MAX as f64).contains(&z) => z as f32,
                _ => return Err(error("z must be -55..-20")),
            };
            let in_range = |v: f64| (-STANCE_FWD_MAX as f64..=STANCE_FWD_MAX as f64).contains(&v);
            let fwd = match &r.fwd {
                None => [0.0; LEGS],
                Some(Value::Array(a)) if a.len() == LEGS => {
                    let mut f = [0.0; LEGS];
                    for (i, v) in a.iter().enumerate() {
                        match v.as_f64() {
                            Some(x) if in_range(x) => f[i] = x as f32,
                            _ => return Err(error("fwd must be a number or 4 numbers in -35..35")),
                        }
                    }
                    f
                }
                Some(v) => match v.as_f64() {
                    Some(x) if in_range(x) => [x as f32; LEGS],
                    _ => return Err(error("fwd must be a number or 4 numbers in -35..35")),
                },
            };
            Ok(Command::Stance { z, fwd })
        }
        "mode" => {
            let speed = match &r.speed {
                None => None,
                Some(v) => match v.as_f64() {
                    Some(x) if (SPEED_MIN as f64..=SPEED_MAX as f64).contains(&x) => Some(x as f32),
                    _ => return Err(error("speed must be 0.25..1")),
                },
            };
            let slew = range(&r.slew, SLEW_RANGE, "slew must be 30..600")?;
            let budget = range(&r.budget, BUDGET_RANGE, "budget must be 60..4000")?;
            let interleave = match &r.interleave {
                None => None,
                Some(v) => Some(v.as_bool().ok_or_else(|| error("interleave must be true or false"))?),
            };
            let stagger = match &r.stagger {
                None => None,
                Some(v) => Some(v.as_bool().ok_or_else(|| error("stagger must be true or false"))?),
            };
            let max_driven = match &r.max_driven {
                None => None,
                Some(v) => match v.as_i64() {
                    Some(n) if (1..=JOINTS as i64).contains(&n) => Some(n as u8),
                    _ => return Err(error("max_driven must be 1..8")),
                },
            };
            let max_moving = match &r.max_moving {
                None => None,
                Some(v) => match v.as_i64() {
                    Some(n) if (1..=JOINTS as i64).contains(&n) => Some(n as u8),
                    _ => return Err(error("max_moving must be 1..8")),
                },
            };
            let disabled = match &r.disabled {
                None => None,
                Some(v) => {
                    let arr = v.as_array().ok_or_else(|| error("disabled must be an array of index 0..7"))?;
                    let mut mask = [false; JOINTS];
                    for x in arr {
                        match x.as_i64() {
                            Some(i) if (0..JOINTS as i64).contains(&i) => mask[i as usize] = true,
                            _ => return Err(error("disabled must be an array of index 0..7")),
                        }
                    }
                    Some(mask)
                }
            };
            let reset = match &r.reset {
                None => false,
                Some(v) => v.as_bool().ok_or_else(|| error("reset must be true or false"))?,
            };
            let autorun = match &r.autorun {
                None => None,
                Some(v) => Some(v.as_bool().ok_or_else(|| error("autorun must be true or false"))?),
            };
            let clear_counts = match &r.clear_counts {
                None => false,
                Some(v) => v.as_bool().ok_or_else(|| error("clear_counts must be true or false"))?,
            };
            let autorun_steps = match &r.autorun_steps {
                None => None,
                s => match int(s) {
                    Some(n) if (1..=MAX_STEPS as i64).contains(&n) => Some(n as u8),
                    _ => return Err(error(&format!("autorun_steps must be 1..{MAX_STEPS}"))),
                },
            };
            let (lo, hi) = PWM_MS_RANGE;
            let pwm_ms = match &r.pwm_ms {
                None => None,
                s => match int(s) {
                    Some(n) if (lo as i64..=hi as i64).contains(&n) => Some(n as u8),
                    _ => return Err(error(&format!("pwm_ms must be {lo}..{hi}"))),
                },
            };
            let autorun_gait = match &r.autorun_gait {
                None => None,
                Some(v) => Some(v.as_str().and_then(AutorunGait::from_name).ok_or_else(|| error("autorun_gait must be walk or forward"))?),
            };
            Ok(Command::Mode {
                dry_run: r.dry_run.as_ref().and_then(Value::as_bool),
                speed,
                slew,
                budget,
                stagger,
                interleave,
                max_moving,
                max_driven,
                disabled,
                reset,
                autorun,
                clear_counts,
                autorun_steps,
                pwm_ms,
                autorun_gait,
            })
        }
        _ => Err(error("unknown cmd")),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn cmd(line: &str) -> Result<Command, Value> {
        parse_line(line).cmd
    }

    #[test]
    fn parses_commands() {
        assert_eq!(cmd(r#"{"cmd":"ping"}"#), Ok(Command::Ping));
        assert_eq!(cmd(r#"{"cmd":"status"}"#), Ok(Command::Status));
        assert_eq!(cmd(r#"{"cmd":"stop"}"#), Ok(Command::Stop));
        assert_eq!(
            cmd(r#"{"cmd":"action","name":"forward","steps":3}"#),
            Ok(Command::Action { action: Action::Forward, steps: 3 })
        );
        assert_eq!(
            cmd(r#"{"cmd":"action","name":"hello"}"#),
            Ok(Command::Action { action: Action::Hello, steps: DEFAULT_STEPS })
        );
        assert_eq!(cmd(r#"{"cmd":"servo","index":7,"deg":200}"#), Ok(Command::Servo { index: 7, deg: 180 }));
        assert_eq!(cmd(r#"{"cmd":"mode","dry_run":true}"#), Ok(Command::Mode { dry_run: Some(true), speed: None, slew: None, budget: None, stagger: None, interleave: None, max_moving: None, max_driven: None, disabled: None, reset: false, autorun: None, clear_counts: false, autorun_steps: None, pwm_ms: None, autorun_gait: None }));
        assert_eq!(cmd(r#"{"cmd":"mode","speed":0.5}"#), Ok(Command::Mode { dry_run: None, speed: Some(0.5), slew: None, budget: None, stagger: None, interleave: None, max_moving: None, max_driven: None, disabled: None, reset: false, autorun: None, clear_counts: false, autorun_steps: None, pwm_ms: None, autorun_gait: None }));
        assert_eq!(
            cmd(r#"{"cmd":"mode","slew":120,"budget":400}"#),
            Ok(Command::Mode { dry_run: None, speed: None, slew: Some(120.0), budget: Some(400.0), stagger: None, interleave: None, max_moving: None, max_driven: None, disabled: None, reset: false, autorun: None, clear_counts: false, autorun_steps: None, pwm_ms: None, autorun_gait: None })
        );
        assert_eq!(cmd(r#"{"cmd":"auth","token":"abc"}"#), Ok(Command::Auth { token: "abc".into() }));
        assert_eq!(cmd(r#"{"cmd":"stance"}"#), Ok(Command::Stance { z: -55.0, fwd: [0.0; 4] }));
        assert_eq!(cmd(r#"{"cmd":"stance","z":-45,"fwd":-10}"#), Ok(Command::Stance { z: -45.0, fwd: [-10.0; 4] }));
        assert_eq!(
            cmd(r#"{"cmd":"stance","fwd":[1,2,3,4]}"#),
            Ok(Command::Stance { z: -55.0, fwd: [1.0, 2.0, 3.0, 4.0] })
        );
        assert_eq!(cmd(r#"{"cmd":"stance","z":-60}"#).unwrap_err()["error"], "z must be -55..-20");
        assert_eq!(cmd(r#"{"cmd":"stance","fwd":[1,2]}"#).unwrap_err()["error"], "fwd must be a number or 4 numbers in -35..35");
        assert_eq!(cmd(r#"{"cmd":"stance","fwd":50}"#).unwrap_err()["error"], "fwd must be a number or 4 numbers in -35..35");
    }

    #[test]
    fn rejects_like_micropython() {
        assert_eq!(cmd("this is not json").unwrap_err()["error"], "invalid json");
        assert_eq!(cmd("[1,2]").unwrap_err()["error"], "invalid json");
        let e = cmd(r#"{"cmd":"action","name":"fly"}"#).unwrap_err();
        assert_eq!(e["error"], "unknown action");
        assert!(e["actions"].as_array().unwrap().iter().any(|v| v == "forward"));
        for bad in ["99", "0", "11", "2.5", "true", "\"2\""] {
            let line = format!(r#"{{"cmd":"action","name":"forward","steps":{bad}}}"#);
            // Rust 版 0.11.0 起上限 10（MicroPython 暫時版仍是 6）
            assert_eq!(cmd(&line).unwrap_err()["error"], "steps must be 1..10", "{bad}");
        }
        assert_eq!(cmd(r#"{"cmd":"servo","index":8,"deg":90}"#).unwrap_err()["error"], "need index 0..7 and integer deg");
        assert_eq!(cmd(r#"{"cmd":"servo","index":1,"deg":9.5}"#).unwrap_err()["error"], "need index 0..7 and integer deg");
        assert_eq!(cmd(r#"{"cmd":"jump"}"#).unwrap_err()["error"], "unknown cmd");
        for bad in ["0.1", "1.5", "\"fast\"", "true"] {
            let line = format!(r#"{{"cmd":"mode","speed":{bad}}}"#);
            assert_eq!(cmd(&line).unwrap_err()["error"], "speed must be 0.25..1", "{bad}");
        }
        assert_eq!(cmd(r#"{"cmd":"mode","slew":10}"#).unwrap_err()["error"], "slew must be 30..600");
        assert_eq!(cmd(r#"{"cmd":"mode","budget":5000}"#).unwrap_err()["error"], "budget must be 60..4000");
        let mut mask = [false; JOINTS];
        mask[4] = true;
        assert_eq!(
            cmd(r#"{"cmd":"mode","stagger":true,"max_moving":3,"disabled":[4]}"#),
            Ok(Command::Mode { dry_run: None, speed: None, slew: None, budget: None, stagger: Some(true), interleave: None, max_moving: Some(3), max_driven: None, disabled: Some(mask), reset: false, autorun: None, clear_counts: false, autorun_steps: None, pwm_ms: None, autorun_gait: None })
        );
        assert_eq!(
            cmd(r#"{"cmd":"mode","disabled":[]}"#),
            Ok(Command::Mode { dry_run: None, speed: None, slew: None, budget: None, stagger: None, interleave: None, max_moving: None, max_driven: None, disabled: Some([false; JOINTS]), reset: false, autorun: None, clear_counts: false, autorun_steps: None, pwm_ms: None, autorun_gait: None })
        );
        assert_eq!(cmd(r#"{"cmd":"mode","max_moving":0}"#).unwrap_err()["error"], "max_moving must be 1..8");
        assert!(matches!(cmd(r#"{"cmd":"mode","max_driven":5}"#), Ok(Command::Mode { max_driven: Some(5), .. })));
        assert_eq!(cmd(r#"{"cmd":"mode","max_driven":9}"#).unwrap_err()["error"], "max_driven must be 1..8");
        assert_eq!(cmd(r#"{"cmd":"mode","disabled":[8]}"#).unwrap_err()["error"], "disabled must be an array of index 0..7");
        assert_eq!(cmd(r#"{"cmd":"mode","stagger":1}"#).unwrap_err()["error"], "stagger must be true or false");
        assert!(matches!(cmd(r#"{"cmd":"mode","reset":true}"#), Ok(Command::Mode { reset: true, .. })));
        assert!(matches!(cmd(r#"{"cmd":"mode","autorun":true}"#), Ok(Command::Mode { autorun: Some(true), .. })));
        assert!(matches!(cmd(r#"{"cmd":"mode","clear_counts":true}"#), Ok(Command::Mode { clear_counts: true, .. })));
        assert_eq!(cmd(r#"{"cmd":"mode","autorun":"on"}"#).unwrap_err()["error"], "autorun must be true or false");
        assert!(matches!(cmd(r#"{"cmd":"mode","autorun_steps":10,"pwm_ms":25}"#), Ok(Command::Mode { autorun_steps: Some(10), pwm_ms: Some(25), .. })));
        assert_eq!(cmd(r#"{"cmd":"mode","autorun_steps":11}"#).unwrap_err()["error"], "autorun_steps must be 1..10");
        assert_eq!(cmd(r#"{"cmd":"mode","pwm_ms":5}"#).unwrap_err()["error"], "pwm_ms must be 10..40");
        assert!(matches!(cmd(r#"{"cmd":"mode","interleave":true,"pwm_ms":40}"#), Ok(Command::Mode { interleave: Some(true), pwm_ms: Some(40), .. })));
        assert_eq!(cmd(r#"{"cmd":"mode","interleave":1}"#).unwrap_err()["error"], "interleave must be true or false");
        assert!(matches!(cmd(r#"{"cmd":"mode","autorun_gait":"forward"}"#), Ok(Command::Mode { autorun_gait: Some(AutorunGait::Forward), .. })));
        assert_eq!(cmd(r#"{"cmd":"mode","autorun_gait":"run"}"#).unwrap_err()["error"], "autorun_gait must be walk or forward");
        assert_eq!(cmd(r#"{"cmd":"mode","pwm_ms":20.5}"#).unwrap_err()["error"], "pwm_ms must be 10..40");
        assert_eq!(cmd(r#"{"cmd":"mode","reset":"yes"}"#).unwrap_err()["error"], "reset must be true or false");
        assert_eq!(cmd(&"x".repeat(MAX_LINE + 1)).unwrap_err()["error"], "line too long");
    }

    #[test]
    fn id_is_echoed() {
        let p = parse_line(r#"{"cmd":"ping","id":42}"#);
        let r = with_id(json!({"ok": true}), &p.id);
        assert_eq!(r["id"], 42);
        let p = parse_line(r#"{"cmd":"ping"}"#);
        assert!(with_id(json!({"ok": true}), &p.id).get("id").is_none());
    }

    #[test]
    fn tool_enum_matches_actions() {
        // 亮亮的 quad_control 工具（tools/liangliang_sim.py）除了 stop、status 以外的動作都要認得
        for name in ["forward", "backward", "turn_left", "turn_right", "dance", "hello", "wave_hand",
                     "push_up", "up_down", "moonwalk", "hide", "scared", "home"] {
            assert!(Action::from_name(name).is_some(), "{name}");
        }
    }
}
