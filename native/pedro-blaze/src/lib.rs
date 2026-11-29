use blaze_ftc::{
    JNI_OnLoad_handler,
    control::{
        hardware::{Direction, LynxHub, UnderlyingHw},
        java_closure_system::{
            JNICrossBulkReadHandler, JNICrossOctoQuadHandler, JNICrossPinpointHandler,
        },
        robot::{OnKillHandler, Robot},
    },
    crossbeam_channel::Receiver,
    serialization::i2c_comms::{
        i2c_device::I2CDeviceHandler,
        pinpoint_i2c::{PinpointI2C, PinpointRegister, PinpointSnapshot},
    },
    telemetry::telemetry::Telemetry,
    threads::repeating_scheduler::REP_SCHED,
};
use jni::{
    JNIEnv,
    objects::{JClass, JDoubleArray, JIntArray},
    sys::{jdouble, jint},
};
use pedro_core::{
    follower::{Action, Follower, Mode},
    math::{Motion, Pose, Vec2},
    wire::{decode_config, decode_path},
};
use std::{
    ffi::c_void,
    panic::catch_unwind,
    sync::{Arc, Mutex},
    time::{Duration, Instant},
};

const AUTO_MODE: i32 = 4;
const STARTUP_GRACE: Duration = Duration::from_secs(1);
const MAX_SAMPLE_AGE: Duration = Duration::from_millis(100);
const READY: i32 = 1;

#[derive(Clone, Copy)]
struct Port {
    address: u8,
    port: u8,
    reversed: bool,
}

struct Run {
    follower: Follower,
    sensor_address: u8,
    bus: u8,
    ports: [Port; 4],
    limit: f64,
    hubs: [Option<&'static LynxHub>; 2],
    start: Option<Instant>,
    last_sample: Option<Instant>,
    status: i32,
}

type SharedRun = Arc<Mutex<Run>>;
static CURRENT: Mutex<Option<SharedRun>> = Mutex::new(None);

impl Run {
    fn hub(&self, address: u8) -> Option<&'static LynxHub> {
        self.hubs
            .into_iter()
            .flatten()
            .find(|hub| hub.module.module_addr == address)
    }

    fn write(&self, powers: [f64; 4]) {
        for (port, power) in self.ports.into_iter().zip(powers) {
            if let Some(hub) = self.hub(port.address) {
                hub.send_motor_command(port.port, power as f32);
            }
        }
    }

    fn halt(&mut self, status: i32) {
        self.follower.stop();
        if self.status >= 0 && self.start.is_some() {
            self.write([0.0; 4]);
        }
        self.status = status;
    }

    fn check_timeout(&mut self, now: Instant) {
        if self.status < 0 {
            return;
        }
        if let Some(last) = self.last_sample {
            if now.duration_since(last) > MAX_SAMPLE_AGE {
                self.halt(-3);
            }
        } else if let Some(start) = self.start {
            if now.duration_since(start) > STARTUP_GRACE {
                self.halt(-3);
            }
        }
    }
}

struct PinpointFollower(SharedRun);

impl I2CDeviceHandler<PinpointI2C, PinpointSnapshot, PinpointRegister> for PinpointFollower {
    fn handle(&mut self, _: &Robot, device: &mut Box<PinpointI2C>, data: &PinpointSnapshot) {
        let Ok(mut run) = self.0.lock() else { return };
        let arrival = Instant::now();
        run.check_timeout(arrival);
        if run.status < 0 {
            return;
        }
        if data.device_status != READY {
            if run.last_sample.is_some() {
                run.halt(-4);
            } else {
                device.fire_bulk_read_request();
            }
            return;
        }
        let motion = Motion {
            pose: Pose::new(
                Vec2::new(data.x_position.into(), data.y_position.into()),
                data.heading.into(),
            ),
            field_velocity: Vec2::new(data.x_velocity.into(), data.y_velocity.into()),
            angular_velocity: data.h_velocity.into(),
        };
        if !motion.finite() {
            run.halt(-4);
            return;
        }
        let Some(start) = run.start else { return };
        run.last_sample = Some(arrival);
        let clock = || start.elapsed().as_secs_f64();
        let output = run.follower.tick_with_clock(
            motion,
            arrival.duration_since(start).as_secs_f64(),
            clock,
        );
        match output.action {
            Action::Drive(power) => run.write(power.wheels(run.limit)),
            Action::Stop => {
                run.halt(-5);
                return;
            }
            Action::Keep => {}
        }
        if output.mode == Mode::Hold && !output.busy {
            run.halt(-1);
            return;
        }
        run.status = if output.mode == Mode::Hold { 2 } else { 1 };
        device.fire_bulk_read_request();
    }
}

struct ClearRun(SharedRun);

impl OnKillHandler for ClearRun {
    fn on_kill(&mut self, _: &Robot) {
        if let Ok(mut run) = self.0.lock() {
            run.status = -1;
            run.hubs = [None, None];
        }
    }
}

fn initialize(robot: &mut Robot) {
    let Some(shared) = CURRENT.lock().ok().and_then(|slot| slot.clone()) else {
        return;
    };
    let Ok(mut run) = shared.lock() else { return };
    if run.start.is_some() || run.status < 0 {
        return;
    }
    run.hubs = [Some(robot.hub_0), robot.hub_1];
    let Some(hub) = run.hub(run.sensor_address) else {
        run.halt(-2);
        return;
    };
    for motor in run.ports {
        let Some(motor_hub) = run.hub(motor.address) else {
            run.halt(-2);
            return;
        };
        let direction = if motor.reversed {
            Direction::Backwards
        } else {
            Direction::Forwards
        };
        motor_hub.set_direction(motor.port, direction);
    }
    let pinpoint = Box::new(PinpointI2C::new(hub, run.bus, 49));
    run.start = Some(Instant::now());
    pinpoint.fire_bulk_read_request();
    robot.add_i2c_device(pinpoint, vec![Box::new(PinpointFollower(shared.clone()))]);
    robot.add_on_kill_handler(ClearRun(shared.clone()));
}

fn run_auto(
    hub: &'static LynxHub,
    expansion: Option<&'static LynxHub>,
    gamepads: &'static Receiver<(Vec<u8>, Vec<u8>)>,
    telemetry: &'static Telemetry,
    mode: i32,
) {
    let setup = match mode {
        AUTO_MODE => initialize,
        0 => initialize_java_callbacks,
        _ => return,
    };
    Robot::new(hub, expansion, gamepads, telemetry, setup).init();
}

static DRIVE_HUBS: Mutex<[Option<&'static LynxHub>; 2]> = Mutex::new([None, None]);

fn drive_hub(address: jint) -> Option<&'static LynxHub> {
    let address = u8::try_from(address).ok()?;
    DRIVE_HUBS
        .lock()
        .ok()?
        .iter()
        .flatten()
        .copied()
        .find(|hub| hub.module.module_addr == address)
}

#[unsafe(no_mangle)]
pub extern "system" fn Java_org_ftcbiobuzz_pedro_BlazeControl_hasModule(
    _: JNIEnv,
    _: JClass,
    address: jint,
) -> jni::sys::jboolean {
    u8::from(drive_hub(address).is_some())
}

#[unsafe(no_mangle)]
pub extern "system" fn Java_org_ftcbiobuzz_pedro_BlazeControl_writeDrive(
    _: JNIEnv,
    _: JClass,
    address: jint,
    p0: jdouble,
    p1: jdouble,
    p2: jdouble,
    p3: jdouble,
) -> jni::sys::jboolean {
    u8::from(
        catch_unwind(|| {
            let hub = drive_hub(address)?;
            let powers = [p0, p1, p2, p3];
            if matches!(&hub.sdk_proxy, UnderlyingHw::OtherHub(_)) {
                // The pinned Blaze runtime rejects grouped sends on RS485.
                for (port, power) in powers.into_iter().enumerate() {
                    if power.is_finite() {
                        hub.send_motor_command(port as u8, power as f32);
                    }
                }
                Some(())
            } else {
                hub.send_motor_commands(powers)
            }
        })
        .ok()
        .flatten()
        .is_some(),
    )
}

mod fast_teleop;
mod bulk_replies;

fn initialize_java_callbacks(robot: &mut Robot) {
    if let Ok(mut hubs) = DRIVE_HUBS.lock() {
        *hubs = [Some(robot.hub_0), robot.hub_1];
    }
    let mut orders = Vec::new();
    fast_teleop::install(robot, &mut orders);
    JNICrossPinpointHandler::put_on_robot(robot, &mut orders);
    JNICrossOctoQuadHandler::put_on_robot(robot, &mut orders);
    JNICrossBulkReadHandler::put_on_robot(robot, true, &mut orders);
    JNICrossBulkReadHandler::put_on_robot(robot, false, &mut orders);
    if !orders.is_empty() {
        let mut scheduler = REP_SCHED.lock().expect("Blaze scheduler poisoned");
        if scheduler.set_orders(orders).is_ok() {
            robot.add_on_kill_handler(scheduler.on_kill_handler());
        } else {
            fast_teleop::abort_start();
        }
    }
}

#[unsafe(no_mangle)]
pub extern "system" fn JNI_OnLoad(_: jni::JavaVM, _: *mut c_void) -> jint {
    catch_unwind(|| JNI_OnLoad_handler(run_auto)).unwrap_or(-1)
}

#[unsafe(no_mangle)]
pub extern "system" fn Java_org_firstinspires_ftc_teamcode_pathing_PedroBlazeAuto_nativeVersion(
    _: JNIEnv,
    _: JClass,
) -> jint {
    2
}

#[unsafe(no_mangle)]
pub extern "system" fn Java_org_firstinspires_ftc_teamcode_pathing_PedroBlazeAuto_nativePrepare(
    env: JNIEnv,
    _: JClass,
    address: jint,
    bus: jint,
    mapping: JIntArray,
    path: JDoubleArray,
    limit: jdouble,
    tuning: JDoubleArray,
) -> jint {
    catch_unwind(|| {
        if !(0.0 < limit && limit <= 1.0 && (0..=3).contains(&bus) && (1..=254).contains(&address))
        {
            return None;
        }
        let mut values = [0; 12];
        if env.get_array_length(&mapping).ok()? != 12 {
            return None;
        }
        env.get_int_array_region(&mapping, 0, &mut values).ok()?;
        let mut ports = Vec::with_capacity(4);
        for motor in values.chunks_exact(3) {
            if !(1..=254).contains(&motor[0]) || !(0..=3).contains(&motor[1]) {
                return None;
            }
            let port = Port {
                address: motor[0] as u8,
                port: motor[1] as u8,
                reversed: motor[2] != 0,
            };
            if ports
                .iter()
                .any(|other: &Port| other.port == port.port && other.address == port.address)
            {
                return None;
            }
            ports.push(port);
        }
        let size = env.get_array_length(&path).ok()? as usize;
        if size > 8192 {
            return None;
        }
        let mut data = vec![0.; size];
        env.get_double_array_region(&path, 0, &mut data).ok()?;
        let length = env.get_array_length(&tuning).ok()?;
        if !matches!(length, 0 | 40) {
            return None;
        }
        let mut profile = [0.0; 40];
        let values = &mut profile[..length as usize];
        env.get_double_array_region(&tuning, 0, values).ok()?;
        let mut follower = Follower::new(decode_config(values)?).ok()?;
        follower.follow(Arc::new(decode_path(&data)?), 0.0);
        let run = Run {
            follower,
            sensor_address: address as u8,
            bus: bus as u8,
            ports: ports.try_into().ok()?,
            limit,
            hubs: [None, None],
            start: None,
            last_sample: None,
            status: 0,
        };
        let mut slot = CURRENT.lock().ok()?;
        if slot.is_some() {
            return None;
        }
        *slot = Some(Arc::new(Mutex::new(run)));
        Some(0)
    })
    .ok()
    .flatten()
    .unwrap_or(-2)
}

#[unsafe(no_mangle)]
pub extern "system" fn Java_org_firstinspires_ftc_teamcode_pathing_PedroBlazeAuto_nativeStatus(
    _: JNIEnv,
    _: JClass,
) -> jint {
    catch_unwind(|| {
        let shared = CURRENT.lock().ok()?.clone()?;
        let mut run = shared.lock().ok()?;
        run.check_timeout(Instant::now());
        Some(run.status)
    })
    .ok()
    .flatten()
    .unwrap_or(-2)
}

#[unsafe(no_mangle)]
pub extern "system" fn Java_org_firstinspires_ftc_teamcode_pathing_PedroBlazeAuto_nativeStop(
    _: JNIEnv,
    _: JClass,
) {
    let _ = catch_unwind(|| {
        let shared = CURRENT.lock().ok()?.take()?;
        shared.lock().ok()?.halt(-1);
        Some(())
    });
}
