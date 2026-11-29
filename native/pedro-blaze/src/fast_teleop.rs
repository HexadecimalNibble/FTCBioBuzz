use blaze_ftc::{
    control::{
        hardware::{LynxHub, UnderlyingHw},
        robot::{BulkReadHandler, OnKillHandler, Robot},
    },
    serialization::{
        i2c_comms::{
            i2c_device::I2CDeviceHandler,
            pinpoint_i2c::{ManagedPinpointPoller, PinpointI2C, PinpointRegister, PinpointSnapshot},
        },
        lynx_commands::{
            base_lynx_command::LynxCommand::LynxGetBulkDataCommand,
            lynx_commands::{LynxGetBulkDataCommandData, LynxGetBulkDataResponseData},
        },
    },
    threads::{repeating_scheduler::Order, tracked_io::TrackedIo},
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
const TICK_PERIOD: Duration = Duration::from_millis(1);
use super::bulk_replies::{BulkReplies, REPLY_TIMEOUT};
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
    requests: BulkReplies,
    bulk_depth: usize,
    refill_on_reply: bool,
    io: Arc<TrackedIo>,
    poller: Option<ManagedPinpointPoller>,
    bulk_peak_us: u64,
    control_peak_us: u64,
    last_tick: Option<Instant>,
    tick_peak_us: u64,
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
        if let Some(previous) = self.last_tick.replace(now) {
            self.tick_peak_us = self.tick_peak_us.max(current_us(now, previous));
        }
        let Some(target) = self.target else { return };
        if now.duration_since(target.updated) > STALE {
            self.target = None;
            self.requests.clear();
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
        self.request_bulk(now);
    }

    fn request_bulk(&mut self, now: Instant) {
        self.requests.expire(now);
        let interval = if self.refill_on_reply { TICK_PERIOD } else { Duration::ZERO };
        if self.requests.may_issue(now, self.bulk_depth, interval)
            && let Some(hub) = self.shooter_hub
            && let Some((packet, id)) = hub.prepare_tracked_lynx_packet(
                LynxGetBulkDataCommand(LynxGetBulkDataCommandData {}), &self.io, now + REPLY_TIMEOUT,
            )
        {
            self.requests.push(id, now);
            hub.send_prepared_packet(packet);
        }
    }

    fn close(&mut self) {
        self.closed = true;
        self.io.cancel();
        self.target = None;
        self.requests.clear();
        self.zero();
    }
}

fn current_us(now: Instant, since: Instant) -> u64 {
    now.saturating_duration_since(since).as_micros() as u64
}

struct PinpointHandler(Session);

impl I2CDeviceHandler<PinpointI2C, PinpointSnapshot, PinpointRegister> for PinpointHandler {
    fn handle(&mut self, _: &Robot, _: &mut Box<PinpointI2C>, _: &PinpointSnapshot) {}

    fn handle_with_timestamp(&mut self, _: &Robot, _: &mut Box<PinpointI2C>, data: &PinpointSnapshot,
        received_at: Instant,
    ) {
        let Ok(mut state) = self.0.lock() else { return };
        if state.closed {
            return;
        }
        if received_at.elapsed() >= STALE || data.device_status != 1 {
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
        state.last_pose = Some((*data, received_at));
        state.pose_sequence += 1;
    }
}

struct ShooterHandler(Session);

impl BulkReadHandler for ShooterHandler {
    fn update(&mut self, _: &Robot, _: &LynxGetBulkDataResponseData) {}

    fn update_with_reference(&mut self, _: &Robot, data: &LynxGetBulkDataResponseData,
        reference: u8, now: Instant,
    ) {
        let Ok(mut state) = self.0.lock() else { return };
        if state.closed {
            return;
        }
        let dispatch = Instant::now();
        state.requests.expire(dispatch);
        let Some(latency) = state.requests.take(reference, now) else { return };
        state.bulk_peak_us = state.bulk_peak_us.max(latency.as_micros() as u64);
        let Some(target) = state.target else { return };
        if dispatch.duration_since(target.updated) > STALE {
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
        state.control_peak_us = state.control_peak_us.max(current_us(Instant::now(), now));
        if state.refill_on_reply {
            state.request_bulk(Instant::now());
        }
    }
}

struct KillFast(Session);
impl OnKillHandler for KillFast {
    fn on_kill(&mut self, _: &Robot) {
        if let Ok(mut state) = self.0.lock() {
            state.close();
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
    let mut pinpoint = Box::new(PinpointI2C::new(pinpoint_hub, state.bus, 0x31));
    let poller = pinpoint.managed_poller(state.io.clone());
    state.poller = Some(poller.clone());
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
        TICK_PERIOD,
        Box::new(move || {
            if let Ok(mut state) = scheduled.try_lock() {
                if !state.closed {
                    let now = Instant::now();
                    poller.tick(now);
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
        state.close();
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
    bulk_depth: jint,
    refill_on_reply: jboolean,
) -> jboolean {
    u8::from(
        catch_unwind(|| {
            if !(0..=3).contains(&bus) || !(0..=3).contains(&port) || !(1..=2).contains(&bulk_depth) {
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
                requests: BulkReplies::new(),
                bulk_depth: bulk_depth as usize,
                refill_on_reply: refill_on_reply != 0,
                io: Arc::new(TrackedIo::default()),
                poller: None,
                bulk_peak_us: 0,
                control_peak_us: 0,
                last_tick: None,
                tick_peak_us: 0,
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
                state.requests.clear();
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
        if state.previous.is_some_and(|(time, _)| time.elapsed() <= STALE) {
            status |= 8;
        }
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
pub extern "system" fn Java_org_ftcbiobuzz_pedro_BlazeControl_readFastTiming(
    env: JNIEnv, _: JClass, out: JDoubleArray,
) {
    let _ = catch_unwind(|| {
        let shared = session()?;
        let mut state = shared.lock().ok()?;
        let pin = state.poller.as_ref()?.stats();
        let (written, dropped, queue_peak) = state.io.stats();
        let pose_age = state.last_pose.map_or(-1.0, |(_, time)| time.elapsed().as_micros() as f64);
        let metrics = [
            pose_age,
            pin.timeouts as f64, pin.rejected as f64, pin.retries as f64,
            state.requests.timeouts as f64, state.requests.ignored as f64,
            written as f64, dropped as f64, queue_peak as f64,
            std::mem::take(&mut state.bulk_peak_us) as f64,
            std::mem::take(&mut state.tick_peak_us) as f64,
            std::mem::take(&mut state.control_peak_us) as f64,
        ];
        drop(state);
        env.set_double_array_region(&out, 0, &metrics).ok()
    });
}

#[unsafe(no_mangle)]
pub extern "system" fn Java_org_ftcbiobuzz_pedro_BlazeControl_stopFastTeleop(_: JNIEnv, _: JClass) {
    let _ = catch_unwind(|| {
        let shared = CURRENT.lock().ok()?.take()?;
        let mut state = shared.lock().ok()?;
        state.close();
        Some(())
    });
}
