use blaze_ftc::{
    control::{
        hardware::{LynxHub, UnderlyingHw},
        robot::{BulkReadHandler, OnKillHandler, Robot},
    },
    serialization::{
        i2c_comms::{
            i2c_device::I2CDeviceHandler,
            pinpoint_i2c::{PinpointI2C, PinpointRegister, PinpointSnapshot},
        },
        lynx_commands::lynx_commands::LynxGetBulkDataResponseData,
    },
    threads::repeating_scheduler::Order,
};
use jni::{
    JNIEnv,
    objects::{JClass, JDoubleArray},
    sys::{jboolean, jdouble, jint},
};
use std::{
    panic::catch_unwind,
    sync::{Arc, Mutex},
    time::{Duration, Instant},
};

const STALE: Duration = Duration::from_millis(100);
const MAX_IN_FLIGHT: usize = 2;
type Session = Arc<Mutex<State>>;
static CURRENT: Mutex<Option<Session>> = Mutex::new(None);

#[derive(Clone, Copy)]
struct Target {
    velocity: f64,
    p: f64,
    d: f64,
    kv: f64,
    updated: Instant,
}

struct State {
    pinpoint_address: u8,
    bus: u8,
    shooter_address: Option<u8>,
    shooter_port: u8,
    direction: f64,
    shooter_hub: Option<&'static LynxHub>,
    closed: bool,
    started: bool,
    target: Option<Target>,
    requests: [Option<Instant>; MAX_IN_FLIGHT],
    pinpoint_pending: Option<Instant>,
    last_pose: Option<(PinpointSnapshot, Instant)>,
    pose_sequence: u64,
    samples: u64,
    velocity: f64,
    power: f64,
    previous: Option<(Instant, f64)>,
}

impl State {
    fn zero(&mut self) {
        self.previous = None;
        if self.power != 0.0 {
            if let Some(hub) = self.shooter_hub {
                hub.send_motor_command(self.shooter_port, 0.0);
            }
            self.power = 0.0;
        }
    }

    fn tick(&mut self, now: Instant) {
        if self.closed {
            return;
        }
        let Some(target) = self.target else { return };
        if now.duration_since(target.updated) > STALE {
            self.target = None;
            self.zero();
            return;
        }
        if self
            .previous
            .is_some_and(|(sample, _)| now.duration_since(sample) > STALE)
        {
            // A lost feedback stream cancels the current output immediately.
            self.zero();
        }
        for request in &mut self.requests {
            if request.is_some_and(|sent| now.duration_since(sent) > STALE) {
                *request = None;
            }
        }
        if let Some(slot) = self.requests.iter_mut().find(|request| request.is_none()) {
            if let Some(hub) = self.shooter_hub {
                *slot = Some(now);
                hub.send_bulk_read();
            }
        }
    }
}

struct PinpointHandler(Session);

impl I2CDeviceHandler<PinpointI2C, PinpointSnapshot, PinpointRegister> for PinpointHandler {
    fn handle(&mut self, _: &Robot, _: &mut Box<PinpointI2C>, data: &PinpointSnapshot) {
        let Ok(mut state) = self.0.lock() else { return };
        if state.closed {
            return;
        }
        state.pinpoint_pending = None;
        if data.device_status != 1 {
            state.last_pose = None;
            return;
        }
        if ![
            data.x_position,
            data.y_position,
            data.heading,
            data.x_velocity,
            data.y_velocity,
            data.h_velocity,
        ]
        .into_iter()
        .all(f32::is_finite)
        {
            state.last_pose = None;
            return;
        }
        state.last_pose = Some((*data, Instant::now()));
        state.pose_sequence += 1;
    }
}

struct ShooterHandler(Session);

impl BulkReadHandler for ShooterHandler {
    fn update(&mut self, _: &Robot, data: &LynxGetBulkDataResponseData) {
        let Ok(mut state) = self.0.lock() else { return };
        if state.closed {
            return;
        }
        let now = Instant::now();
        let Some(slot) = state
            .requests
            .iter_mut()
            .filter(|slot| slot.is_some())
            .min_by_key(|slot| **slot)
        else {
            return;
        };
        let Some(requested) = slot.take() else { return };
        if now.duration_since(requested) > STALE {
            return;
        }
        let Some(target) = state.target else { return };
        if now.duration_since(target.updated) > STALE {
            state.zero();
            return;
        }
        let Some(hub) = state.shooter_hub else { return };
        let counts_per_second = data.motors[state.shooter_port as usize].velocity;
        let measured =
            f64::from(counts_per_second) * (std::f64::consts::TAU / 28.0) * state.direction;
        let error = target.velocity - measured;
        let derivative = state.previous.map_or(0.0, |(previous, previous_error)| {
            let dt = now.duration_since(previous).as_secs_f64();
            if dt > 0.0 {
                (error - previous_error) / dt
            } else {
                0.0
            }
        });
        let power = (target.p * error + target.d * derivative + target.kv * target.velocity)
            .clamp(-1.0, 1.0);
        if !power.is_finite() {
            state.target = None;
            state.zero();
            return;
        }
        hub.send_motor_command(state.shooter_port, (power * state.direction) as f32);
        state.previous = Some((now, error));
        state.velocity = measured;
        state.power = power;
        state.samples += 1;
    }
}

struct KillFast(Session);
impl OnKillHandler for KillFast {
    fn on_kill(&mut self, _: &Robot) {
        if let Ok(mut state) = self.0.lock() {
            state.closed = true;
            state.target = None;
            state.zero();
        }
    }
}

pub fn install(robot: &mut Robot, orders: &mut Vec<Order>) {
    let Some(shared) = session() else { return };
    let Ok(mut state) = shared.lock() else { return };
    let find = |address| {
        [Some(robot.hub_0), robot.hub_1]
            .into_iter()
            .flatten()
            .find(|hub| hub.module.module_addr == address)
    };
    let Some(pinpoint_hub) = find(state.pinpoint_address) else {
        return;
    };
    // RS485 sends can block on Blaze's response lockout. Keep them off the 1 ms scheduler.
    if matches!(&pinpoint_hub.sdk_proxy, UnderlyingHw::OtherHub(_)) {
        return;
    }
    let shooter_hub = state
        .shooter_address
        .and_then(find)
        .filter(|hub| matches!(&hub.sdk_proxy, UnderlyingHw::DirectProxy(_)));
    state.shooter_hub = shooter_hub;
    state.started = true;
    let pinpoint = Box::new(PinpointI2C::new(pinpoint_hub, state.bus, 49));
    let mut poll_pinpoint = pinpoint.fire_bulk_read_req_func();
    robot.add_i2c_device(pinpoint, vec![Box::new(PinpointHandler(shared.clone()))]);
    if let Some(hub) = shooter_hub {
        if hub.module.module_addr == robot.hub_0.module.module_addr {
            robot.add_hub_0_handler(ShooterHandler(shared.clone()));
        } else {
            robot.add_hub_1_handler(ShooterHandler(shared.clone()));
        }
    }
    robot.add_on_kill_handler(KillFast(shared.clone()));
    let scheduled = shared.clone();
    orders.push(Order::new(
        Duration::ZERO,
        Duration::from_millis(1),
        Box::new(move || {
            if let Ok(mut state) = scheduled.try_lock() {
                if !state.closed {
                    let now = Instant::now();
                    if state
                        .pinpoint_pending
                        .is_none_or(|sent| now.duration_since(sent) > STALE)
                    {
                        state.pinpoint_pending = Some(now);
                        poll_pinpoint();
                    }
                    state.tick(now);
                }
            }
        }),
    ));
}

pub fn abort_start() {
    if let Some(shared) = session()
        && let Ok(mut state) = shared.lock()
    {
        state.started = false;
        state.closed = true;
    }
}

fn session() -> Option<Session> {
    CURRENT.lock().ok()?.clone()
}

#[unsafe(no_mangle)]
pub extern "system" fn Java_org_ftcbiobuzz_pedro_BlazeControl_prepareFastTeleop(
    _: JNIEnv,
    _: JClass,
    pinpoint: jint,
    bus: jint,
    shooter: jint,
    port: jint,
    reverse: jboolean,
) -> jboolean {
    u8::from(
        catch_unwind(|| {
            if !(0..=3).contains(&bus) || !(0..=3).contains(&port) {
                return None;
            }
            let state = State {
                pinpoint_address: u8::try_from(pinpoint).ok()?,
                bus: bus as u8,
                shooter_address: u8::try_from(shooter).ok(),
                shooter_port: port as u8,
                direction: if reverse == 0 { 1.0 } else { -1.0 },
                shooter_hub: None,
                closed: false,
                started: false,
                target: None,
                requests: [None; MAX_IN_FLIGHT],
                pinpoint_pending: None,
                last_pose: None,
                pose_sequence: 0,
                samples: 0,
                velocity: 0.0,
                power: 0.0,
                previous: None,
            };
            let mut slot = CURRENT.lock().ok()?;
            if slot.is_some() {
                return None;
            }
            *slot = Some(Arc::new(Mutex::new(state)));
            Some(())
        })
        .ok()
        .flatten()
        .is_some(),
    )
}

#[unsafe(no_mangle)]
pub extern "system" fn Java_org_ftcbiobuzz_pedro_BlazeControl_setShooter(
    _: JNIEnv,
    _: JClass,
    velocity: jdouble,
    p: jdouble,
    d: jdouble,
    kv: jdouble,
) -> jboolean {
    u8::from(
        catch_unwind(|| {
            let shared = session()?;
            let mut state = shared.lock().ok()?;
            if state.closed || state.shooter_hub.is_none() {
                return None;
            }
            if velocity == 0.0 || ![velocity, p, d, kv].into_iter().all(f64::is_finite) {
                state.target = None;
                state.zero();
                return Some(());
            }
            state.target = Some(Target {
                velocity,
                p,
                d,
                kv,
                updated: Instant::now(),
            });
            Some(())
        })
        .ok()
        .flatten()
        .is_some(),
    )
}

#[unsafe(no_mangle)]
pub extern "system" fn Java_org_ftcbiobuzz_pedro_BlazeControl_readFastTeleop(
    env: JNIEnv,
    _: JClass,
    out: JDoubleArray,
) -> jint {
    catch_unwind(|| {
        let shared = session()?;
        let state = shared.lock().ok()?;
        if state.closed || !state.started {
            return None;
        }
        let mut values = [0.0; 10];
        let mut status = 1 | if state.shooter_hub.is_some() { 4 } else { 0 };
        if let Some((pose, _)) = state.last_pose.filter(|(_, time)| time.elapsed() <= STALE) {
            values[..6].copy_from_slice(&[
                pose.x_position.into(),
                pose.y_position.into(),
                pose.heading.into(),
                pose.x_velocity.into(),
                pose.y_velocity.into(),
                pose.h_velocity.into(),
            ]);
            status |= 2;
        }
        values[6..].copy_from_slice(&[
            state.pose_sequence as f64,
            state.samples as f64,
            state.velocity,
            state.power,
        ]);
        drop(state);
        env.set_double_array_region(&out, 0, &values).ok()?;
        Some(status)
    })
    .ok()
    .flatten()
    .unwrap_or(0)
}

#[unsafe(no_mangle)]
pub extern "system" fn Java_org_ftcbiobuzz_pedro_BlazeControl_stopFastTeleop(_: JNIEnv, _: JClass) {
    let _ = catch_unwind(|| {
        let shared = CURRENT.lock().ok()?.take()?;
        let mut state = shared.lock().ok()?;
        state.closed = true;
        state.target = None;
        state.zero();
        Some(())
    });
}
