use jni::{
    JNIEnv,
    objects::{JByteBuffer, JClass, JDoubleArray},
    sys::{jdouble, jint, jlong},
};
use pedro_core::{
    drive::Drive,
    follower::{Action, Follower, Mode},
    math::{Motion, Pose, Vec2},
    wire::{decode_config, decode_path},
};
use std::{
    collections::HashMap,
    panic::catch_unwind,
    sync::{
        Arc, Mutex, OnceLock,
        atomic::{AtomicI64, Ordering},
    },
    time::Instant,
};

struct Session {
    follower: Follower,
    started: Instant,
    power_limit: f64,
}

type SessionRef = Arc<Mutex<Session>>;
static SESSIONS: OnceLock<Mutex<HashMap<i64, SessionRef>>> = OnceLock::new();
static NEXT: AtomicI64 = AtomicI64::new(1);

fn sessions() -> &'static Mutex<HashMap<i64, SessionRef>> {
    SESSIONS.get_or_init(|| Mutex::new(HashMap::new()))
}

fn with_session<T>(id: i64, action: impl FnOnce(&mut Session) -> Option<T>) -> Option<T> {
    let session = sessions().lock().ok()?.get(&id)?.clone();
    let mut session = session.lock().ok()?;
    action(&mut session)
}

#[unsafe(no_mangle)]
pub extern "system" fn Java_org_firstinspires_ftc_teamcode_pathing_NativeFollower_nativeVersion(
    _: JNIEnv,
    _: JClass,
) -> jint {
    2
}

#[unsafe(no_mangle)]
pub extern "system" fn Java_org_firstinspires_ftc_teamcode_pathing_NativeFollower_nativeCreate(
    env: JNIEnv,
    _: JClass,
    power_limit: jdouble,
    tuning: JDoubleArray,
) -> jlong {
    catch_unwind(|| {
        if !(0.0 < power_limit && power_limit <= 1.0) {
            return None;
        }
        let length = env.get_array_length(&tuning).ok()?;
        if !matches!(length, 0 | 40) {
            return None;
        }
        let mut profile = [0.0; 40];
        let values = &mut profile[..length as usize];
        env.get_double_array_region(&tuning, 0, values).ok()?;
        let id = NEXT.fetch_add(1, Ordering::Relaxed);
        let session = Session {
            follower: Follower::new(decode_config(values)?).ok()?,
            started: Instant::now(),
            power_limit,
        };
        sessions()
            .lock()
            .ok()?
            .insert(id, Arc::new(Mutex::new(session)));
        Some(id)
    })
    .ok()
    .flatten()
    .unwrap_or(0)
}

#[unsafe(no_mangle)]
pub extern "system" fn Java_org_firstinspires_ftc_teamcode_pathing_NativeFollower_nativeClose(
    _: JNIEnv,
    _: JClass,
    id: jlong,
) {
    if let Ok(mut sessions) = sessions().lock() {
        sessions.remove(&id);
    }
}

#[unsafe(no_mangle)]
pub extern "system" fn Java_org_firstinspires_ftc_teamcode_pathing_NativeFollower_nativeFollow(
    env: JNIEnv,
    _: JClass,
    id: jlong,
    path: JDoubleArray,
) -> jint {
    catch_unwind(|| {
        let size = env.get_array_length(&path).ok()? as usize;
        if size > 8192 {
            return None;
        }
        let mut data = vec![0.; size];
        env.get_double_array_region(&path, 0, &mut data).ok()?;
        let path = decode_path(&data)?;
        with_session(id, |session| {
            session
                .follower
                .follow(Arc::new(path), session.started.elapsed().as_secs_f64());
            Some(0)
        })
    })
    .ok()
    .flatten()
    .unwrap_or(-1)
}

#[unsafe(no_mangle)]
pub extern "system" fn Java_org_firstinspires_ftc_teamcode_pathing_NativeFollower_nativeCommand(
    _: JNIEnv,
    _: JClass,
    id: jlong,
    command: jint,
    a: jdouble,
    b: jdouble,
    c: jdouble,
    scaled: jint,
) -> jint {
    catch_unwind(|| {
        if ![a, b, c].into_iter().all(f64::is_finite) {
            return None;
        }
        with_session(id, |session| {
            match command {
                0 => session.follower.stop(),
                1 => session
                    .follower
                    .hold(Pose::new(Vec2::new(a, b), c), scaled != 0),
                2 => session.follower.manual(Drive::new(Vec2::new(a, b), c)),
                _ => return None,
            }
            Some(0)
        })
    })
    .ok()
    .flatten()
    .unwrap_or(-1)
}

#[unsafe(no_mangle)]
pub extern "system" fn Java_org_firstinspires_ftc_teamcode_pathing_NativeFollower_nativeTick(
    env: JNIEnv,
    _: JClass,
    id: jlong,
    io: JByteBuffer,
) -> jint {
    catch_unwind(|| {
        const SIZE: usize = 136;
        if env.get_direct_buffer_capacity(&io).ok()? != SIZE {
            return None;
        }
        let ptr = env.get_direct_buffer_address(&io).ok()?;
        // Java owns this direct buffer and holds its session monitor for the call.
        let bytes = unsafe { std::slice::from_raw_parts_mut(ptr, SIZE) };
        let read =
            |index: usize| f64::from_le_bytes(bytes[index * 8..index * 8 + 8].try_into().unwrap());
        let motion = Motion {
            pose: Pose::new(Vec2::new(read(0), read(1)), read(2)),
            field_velocity: Vec2::new(read(3), read(4)),
            angular_velocity: read(5),
        };
        let (output, limit) = with_session(id, |session| {
            let time = || session.started.elapsed().as_secs_f64();
            Some((
                session.follower.tick_with_clock(motion, time(), time),
                session.power_limit,
            ))
        })?;
        let (kind, wheels) = match output.action {
            Action::Stop => (0, [0.0; 4]),
            Action::Keep => (1, [0.0; 4]),
            Action::Drive(drive) => (2, drive.wheels(limit)),
        };
        let mode = match output.mode {
            Mode::Idle => 0.,
            Mode::Follow => 1.,
            Mode::Hold => 2.,
            Mode::Manual => 3.,
        };
        let [fl, fr, bl, br] = wheels;
        let values = [
            fl,
            fr,
            bl,
            br,
            mode,
            output.segment as f64,
            output.closest_t,
            output.projected_t,
            f64::from(output.busy),
            f64::from(output.braking),
            output.target_velocity,
        ];
        for (slot, value) in bytes.as_chunks_mut::<8>().0.iter_mut().skip(6).zip(values) {
            *slot = value.to_le_bytes();
        }
        Some(kind)
    })
    .ok()
    .flatten()
    .unwrap_or(-1)
}

#[unsafe(no_mangle)]
pub extern "system" fn Java_org_firstinspires_ftc_teamcode_pathing_RustPaths_prepareProjection(
    env: JNIEnv,
    _: JClass,
    points: JDoubleArray,
    projection: JByteBuffer,
) -> jni::sys::jboolean {
    catch_unwind(|| {
        let length = env.get_array_length(&points).ok()? as usize;
        if !(6..=64).contains(&length) || !length.is_multiple_of(2) {
            return None;
        }
        let mut values = [0.0; 64];
        env.get_double_array_region(&points, 0, &mut values[..length])
            .ok()?;
        let vertices: Vec<_> = values[..length]
            .as_chunks::<2>()
            .0
            .iter()
            .map(|&[x, y]| Vec2::new(x, y))
            .collect();
        let pedro_core::geometry::Curve::Bezier(curve) =
            pedro_core::geometry::Curve::bezier(&vertices).ok()?
        else {
            return None;
        };
        let (coefficients, seeds) = curve.projection_data();
        let size = (coefficients.len() + seeds.len()) * std::mem::size_of::<Vec2>();
        if env.get_direct_buffer_capacity(&projection).ok()? != size {
            return None;
        }
        let address = env.get_direct_buffer_address(&projection).ok()? as *mut Vec2;
        if !address.is_aligned() {
            return None;
        }
        // Java owns the direct buffer and initializes it before publishing the curve.
        let destination =
            unsafe { std::slice::from_raw_parts_mut(address, coefficients.len() + seeds.len()) };
        destination[..coefficients.len()].copy_from_slice(coefficients);
        destination[coefficients.len()..].copy_from_slice(seeds);
        Some(1)
    })
    .ok()
    .flatten()
    .unwrap_or(0)
}

#[unsafe(no_mangle)]
pub extern "system" fn Java_org_firstinspires_ftc_teamcode_pathing_RustPaths_project(
    env: JNIEnv,
    _: JClass,
    projection: JByteBuffer,
    x: jdouble,
    y: jdouble,
    guess: jdouble,
) -> jdouble {
    let Some(size) = env.get_direct_buffer_capacity(&projection).ok() else {
        return f64::NAN;
    };
    let width = std::mem::size_of::<Vec2>();
    if !size.is_multiple_of(width) || !(14..=43).contains(&(size / width)) {
        return f64::NAN;
    }
    let Some(address) = env.get_direct_buffer_address(&projection).ok() else {
        return f64::NAN;
    };
    let address = address as *const Vec2;
    if !address.is_aligned() {
        return f64::NAN;
    }
    // The direct buffer is a private, initialized, immutable collection of C-layout Vec2 entries.
    let data = unsafe { std::slice::from_raw_parts(address, size / width) };
    let (coefficients, seeds) = data.split_at(data.len() - 11);
    let Ok(seeds) = seeds.try_into() else {
        return f64::NAN;
    };
    pedro_core::geometry::closest_bezier(coefficients, seeds, Vec2::new(x, y), guess)
}
