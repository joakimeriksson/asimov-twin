//! The stand-still controller for the Asimov 1's motion control board (phase 7), on the board's
//! Linux: it sends each motor its ENCOS MIT command (a joint position and PD gains, which the
//! motor's own loop holds) every 5 ms over SocketCAN, and checks that every motor answers.
//!
//!     standstill [COMMANDS [SECONDS [imu|noimu]]]      (defaults: /etc/standstill.txt, 12, imu)
//!
//! With the IMU (the board's LSM6DSV on I2C7, at 0x6A, read through /dev/i2c-7 as the robot's
//! own software does), the ankles damp the body's rotation: each cycle the gyroscope's pitch and
//! roll rates move the ankle pitch and roll targets by GYRO_DAMPING rad per rad/s, against the
//! rotation. In the bridge's model this raises the forward and backward push the robot survives
//! by about a quarter (0.1 would limit-cycle; see
//! AS1-README.md). `noimu` holds the plain crouch, for comparison.
//!
//! COMMANDS has a line per motor: the bus's SPI device (`spi0.1`), the CAN ID in hex, the 8 data
//! bytes in hex (controller/frames.py writes it from the bridge's codec). Each bus is found by
//! its SPI device (`/sys/bus/spi/devices/spi0.1/net/*`), never by `canN`.
//!
//! No libc: static, raw Linux system calls (aarch64), so it builds with the Rust target and
//! linker every toolchain has. It prints a line a second and, at the end,
//! `STANDSTILL_DONE sent=N replies=N missing=N errors=N`.
#![no_std]
#![no_main]
// memcpy and friends below take byte pointers where libc's take void pointers: the same ABI
#![allow(suspicious_runtime_symbol_definitions)]

use core::arch::asm;

const PERIOD_NS: i64 = 5_000_000; // 200 Hz
const MAX_BUSES: usize = 8;
const MAX_MOTORS: usize = 32;
/// rad of ankle target per rad/s of body rotation (prototyped against the bridge's physics)
const GYRO_DAMPING: f32 = 0.05;
// the LSM6DSV on I2C7
const I2C_SLAVE: usize = 0x0703;
const IMU_ADDR: usize = 0x6a;
const GYRO_RAD_PER_LSB: f32 = 17.5e-3 * 0.017_453_292; // ±500 dps (CTRL6 FS_G = 2)
const ACCEL_MS2_PER_LSB: f32 = 0.122e-3 * 9.806_65; // ±4 g (CTRL8 FS_XL = 1)

// ---------------------------------------------------------------- system calls (aarch64)

unsafe fn sys(n: usize, a: usize, b: usize, c: usize, d: usize, e: usize, f: usize) -> isize {
    let r: isize;
    unsafe { asm!("svc 0", in("x8") n, inlateout("x0") a as isize => r, in("x1") b, in("x2") c, in("x3") d, in("x4") e, in("x5") f, options(nostack)) };
    r
}
const SYS_OPENAT: usize = 56;
const SYS_CLOSE: usize = 57;
const SYS_GETDENTS64: usize = 61;
const SYS_READ: usize = 63;
const SYS_WRITE: usize = 64;
const SYS_EXIT_GROUP: usize = 94;
const SYS_CLOCK_GETTIME: usize = 113;
const SYS_CLOCK_NANOSLEEP: usize = 115;
const SYS_IOCTL: usize = 29;
const SYS_SOCKET: usize = 198;
const SYS_BIND: usize = 200;
const SYS_SENDTO: usize = 206;
const SYS_RECVFROM: usize = 207;
const AT_FDCWD: isize = -100;
const CLOCK_MONOTONIC: usize = 1;
const TIMER_ABSTIME: usize = 1;
const AF_CAN: usize = 29;
const SOCK_RAW: usize = 3;
const CAN_RAW: usize = 1;
const SIOCGIFINDEX: usize = 0x8933;
const MSG_DONTWAIT: usize = 0x40;

fn write(fd: usize, b: &[u8]) { unsafe { sys(SYS_WRITE, fd, b.as_ptr() as usize, b.len(), 0, 0, 0) }; }
fn exit(code: usize) -> ! { unsafe { sys(SYS_EXIT_GROUP, code, 0, 0, 0, 0, 0) }; loop {} }
fn die(msg: &str) -> ! { write(2, b"standstill: "); write(2, msg.as_bytes()); write(2, b"\n"); exit(1) }

/// A NUL-terminated path in a buffer.
struct Path { buf: [u8; 128], len: usize }
impl Path {
    fn new() -> Self { Path { buf: [0; 128], len: 0 } }
    fn push(&mut self, s: &[u8]) -> &mut Self {
        for &c in s { if self.len < 127 { self.buf[self.len] = c; self.len += 1 } }
        self.buf[self.len] = 0;
        self
    }
}
fn open(p: &Path, flags: usize) -> isize { unsafe { sys(SYS_OPENAT, AT_FDCWD as usize, p.buf.as_ptr() as usize, flags, 0, 0, 0) } }
/// A whole (small) file into `buf`; its length.
fn read_file(p: &Path, buf: &mut [u8]) -> Option<usize> {
    let fd = open(p, 0);
    if fd < 0 { return None }
    let mut n = 0;
    loop {
        let r = unsafe { sys(SYS_READ, fd as usize, buf[n..].as_mut_ptr() as usize, buf.len() - n, 0, 0, 0) };
        if r <= 0 { break }
        n += r as usize;
        if n == buf.len() { break }
    }
    unsafe { sys(SYS_CLOSE, fd as usize, 0, 0, 0, 0, 0) };
    Some(n)
}
fn now_ns() -> i64 {
    let mut ts = [0i64; 2];
    unsafe { sys(SYS_CLOCK_GETTIME, CLOCK_MONOTONIC, ts.as_mut_ptr() as usize, 0, 0, 0, 0) };
    ts[0] * 1_000_000_000 + ts[1]
}
fn sleep_until(t: i64) {
    let ts = [t / 1_000_000_000, t % 1_000_000_000];
    unsafe { sys(SYS_CLOCK_NANOSLEEP, CLOCK_MONOTONIC, TIMER_ABSTIME, ts.as_ptr() as usize, 0, 0, 0) };
}

// ---------------------------------------------------------------- text

struct Out { buf: [u8; 256], len: usize }
impl Out {
    fn new() -> Self { Out { buf: [0; 256], len: 0 } }
    fn s(&mut self, s: &str) -> &mut Self { for &c in s.as_bytes() { if self.len < 256 { self.buf[self.len] = c; self.len += 1 } } self }
    fn n(&mut self, mut v: u64) -> &mut Self {
        let mut d = [0u8; 20];
        let mut i = 20;
        loop { i -= 1; d[i] = b'0' + (v % 10) as u8; v /= 10; if v == 0 { break } }
        for &c in &d[i..] { if self.len < 256 { self.buf[self.len] = c; self.len += 1 } }
        self
    }
    fn print(&mut self) { self.s("\n"); write(1, &self.buf[..self.len]); self.len = 0; }
}
/// A signed number with three decimals.
fn milli(o: &mut Out, v: f32) {
    if v < 0.0 { o.s("-"); }
    let m = (if v < 0.0 { -v } else { v } * 1000.0 + 0.5) as u64;
    o.n(m / 1000).s(".");
    let f = m % 1000;
    if f < 100 { o.s("0"); }
    if f < 10 { o.s("0"); }
    o.n(f);
}
fn hex(c: u8) -> Option<u8> {
    match c { b'0'..=b'9' => Some(c - b'0'), b'a'..=b'f' => Some(c - b'a' + 10), b'A'..=b'F' => Some(c - b'A' + 10), _ => None }
}

// ---------------------------------------------------------------- the controller

#[derive(Clone, Copy)]
struct Bus { spi: [u8; 16], spi_len: usize, fd: usize }
#[derive(Clone, Copy)]
struct Motor { bus: usize, id: u32, data: [u8; 8], replies: u64, errors: u64, last: u64 }

/// The interface name of the CAN controller on SPI device `spi`.
fn ifname(spi: &[u8], name: &mut [u8; 16]) -> bool {
    let mut p = Path::new();
    p.push(b"/sys/bus/spi/devices/").push(spi).push(b"/net");
    // read-only is enough for getdents64 (O_DIRECTORY's value differs between architectures)
    let fd = open(&p, 0);
    if fd < 0 { return false }
    let mut buf = [0u8; 512];
    let n = unsafe { sys(SYS_GETDENTS64, fd as usize, buf.as_mut_ptr() as usize, buf.len(), 0, 0, 0) };
    unsafe { sys(SYS_CLOSE, fd as usize, 0, 0, 0, 0, 0) };
    let mut at = 0;
    while n > 0 && at + 19 < n as usize {
        // struct linux_dirent64: ino u64, off i64, reclen u16, type u8, name
        let reclen = u16::from_ne_bytes([buf[at + 16], buf[at + 17]]) as usize;
        let nm = &buf[at + 19..at + reclen];
        let len = nm.iter().position(|&c| c == 0).unwrap_or(nm.len());
        if !(nm[..len] == *b"." || nm[..len] == *b"..") && len < 16 {
            name[..len].copy_from_slice(&nm[..len]);
            name[len] = 0;
            return true;
        }
        if reclen == 0 { break }
        at += reclen;
    }
    false
}

fn can_socket(spi: &[u8]) -> usize {
    let mut name = [0u8; 16];
    if !ifname(spi, &mut name) { die("a bus's SPI device has no CAN interface (is mcp251xfd loaded?)") }
    let fd = unsafe { sys(SYS_SOCKET, AF_CAN, SOCK_RAW, CAN_RAW, 0, 0, 0) };
    if fd < 0 { die("no CAN socket (is can-raw loaded?)") }
    // struct ifreq: the name, then the index
    let mut ifr = [0u8; 40];
    ifr[..16].copy_from_slice(&name);
    if unsafe { sys(SYS_IOCTL, fd as usize, SIOCGIFINDEX, ifr.as_mut_ptr() as usize, 0, 0, 0) } < 0 { die("SIOCGIFINDEX") }
    // struct sockaddr_can: family u16, (pad), ifindex i32, addresses
    let mut sa = [0u8; 24];
    sa[..2].copy_from_slice(&(AF_CAN as u16).to_ne_bytes());
    sa[4..8].copy_from_slice(&ifr[16..20]);
    if unsafe { sys(SYS_BIND, fd as usize, sa.as_ptr() as usize, sa.len(), 0, 0, 0) } < 0 { die("bind (is the interface up?)") }
    fd as usize
}

// ---------------------------------------------------------------- the IMU

/// i2c-dev: a register write, or a register read (a write of the address, then a read).
fn i2c_write(fd: usize, b: &[u8]) -> bool { unsafe { sys(SYS_WRITE, fd, b.as_ptr() as usize, b.len(), 0, 0, 0) == b.len() as isize } }
fn i2c_read(fd: usize, reg: u8, buf: &mut [u8]) -> bool {
    i2c_write(fd, &[reg]) && unsafe { sys(SYS_READ, fd, buf.as_mut_ptr() as usize, buf.len(), 0, 0, 0) == buf.len() as isize }
}

/// Open /dev/i2c-7, check WHO_AM_I and start both sensors at 960 Hz.
fn imu_open() -> Option<usize> {
    let mut p = Path::new();
    p.push(b"/dev/i2c-7");
    let fd = open(&p, 2); // O_RDWR
    if fd < 0 { return None }
    let fd = fd as usize;
    if unsafe { sys(SYS_IOCTL, fd, I2C_SLAVE, IMU_ADDR, 0, 0, 0) } < 0 { return None }
    let mut id = [0u8];
    if !i2c_read(fd, 0x0f, &mut id) || id[0] != 0x70 {
        Out::new().s("standstill: WHO_AM_I ").n(id[0] as u64).s(", not an LSM6DSV (0x70 = 112)").print();
        return None;
    }
    // CTRL3: BDU, IF_INC; CTRL1/CTRL2: accelerometer and gyroscope at 960 Hz; CTRL6: ±500 dps; CTRL8: ±4 g
    let ok = i2c_write(fd, &[0x12, 0x44]) && i2c_write(fd, &[0x10, 0x09, 0x09]) && i2c_write(fd, &[0x15, 0x02]) && i2c_write(fd, &[0x17, 0x01]);
    if ok { Some(fd) } else { None }
}

/// Gyroscope (rad/s) and accelerometer (m/s²), in the chip's axes.
fn imu_read(fd: usize) -> Option<([f32; 3], [f32; 3])> {
    let mut b = [0u8; 12];
    if !i2c_read(fd, 0x22, &mut b) { return None }
    let v = |i: usize| i16::from_le_bytes([b[2 * i], b[2 * i + 1]]) as f32;
    Some(([v(0) * GYRO_RAD_PER_LSB, v(1) * GYRO_RAD_PER_LSB, v(2) * GYRO_RAD_PER_LSB], [v(3) * ACCEL_MS2_PER_LSB, v(4) * ACCEL_MS2_PER_LSB, v(5) * ACCEL_MS2_PER_LSB]))
}

/// The MIT command `data` with its position target moved by `delta` rad (bits 24..39, ±12.5 rad).
fn nudge(data: &[u8; 8], delta: f32) -> [u8; 8] {
    let raw = u16::from_be_bytes([data[3], data[4]]) as f32;
    let p = -12.5 + raw * 25.0 / 65535.0 + delta;
    let p = if p < -12.5 { -12.5 } else if p > 12.5 { 12.5 } else { p };
    let mut out = *data;
    out[3..5].copy_from_slice(&(((p + 12.5) / 25.0 * 65535.0) as u16).to_be_bytes());
    out
}

#[unsafe(no_mangle)]
pub extern "C" fn _start() -> ! {
    // arguments, from /proc/self/cmdline (NUL-separated)
    let mut cmd = [0u8; 512];
    let mut p = Path::new();
    p.push(b"/proc/self/cmdline");
    let n = read_file(&p, &mut cmd).unwrap_or(0);
    let mut args = cmd[..n].split(|&c| c == 0).skip(1).filter(|a| !a.is_empty());
    let mut file = Path::new();
    file.push(args.next().unwrap_or(b"/etc/standstill.txt"));
    let seconds = args.next().map_or(12, |a| a.iter().fold(0u64, |v, &c| v * 10 + (c.wrapping_sub(b'0') as u64 % 10)));
    let want_imu = args.next() != Some(b"noimu".as_slice());

    // the commands
    let mut text = [0u8; 8192];
    let n = read_file(&file, &mut text).unwrap_or_else(|| die("cannot read the command file"));
    let mut buses = [Bus { spi: [0; 16], spi_len: 0, fd: 0 }; MAX_BUSES];
    let mut nb = 0;
    let mut motors = [Motor { bus: 0, id: 0, data: [0; 8], replies: 0, errors: 0, last: 0 }; MAX_MOTORS];
    let mut nm = 0;
    for line in text[..n].split(|&c| c == b'\n') {
        let line = &line[..line.iter().position(|&c| c == b'#').unwrap_or(line.len())];
        let mut w = line.split(|&c| c == b' ' || c == b'\t').filter(|w| !w.is_empty());
        let (Some(spi), Some(id), Some(data)) = (w.next(), w.next(), w.next()) else { continue };
        if data.len() != 16 || spi.len() >= 16 || nm == MAX_MOTORS { die("bad command line") }
        let b = match buses[..nb].iter().position(|b| &b.spi[..b.spi_len] == spi) {
            Some(b) => b,
            None => {
                if nb == MAX_BUSES { die("too many buses") }
                buses[nb].spi[..spi.len()].copy_from_slice(spi);
                buses[nb].spi_len = spi.len();
                nb += 1;
                nb - 1
            }
        };
        let m = &mut motors[nm];
        m.bus = b;
        m.id = id.iter().try_fold(0u32, |v, &c| hex(c).map(|d| v * 16 + d as u32)).unwrap_or_else(|| die("bad CAN ID"));
        for k in 0..8 {
            m.data[k] = match (hex(data[2 * k]), hex(data[2 * k + 1])) { (Some(h), Some(l)) => h << 4 | l, _ => die("bad data") };
        }
        nm += 1;
    }
    for b in buses[..nb].iter_mut() { b.fd = can_socket(&b.spi[..b.spi_len]) }
    Out::new().s("standstill: ").n(nm as u64).s(" motors on ").n(nb as u64).s(" buses, 200 Hz for ").n(seconds).s(" s").print();
    let imu = if want_imu { imu_open() } else { None };
    Out::new().s("standstill: IMU ").s(match (want_imu, imu) { (false, _) => "off (noimu)", (true, Some(_)) => "LSM6DSV on /dev/i2c-7, ankle gyro damping", (true, None) => "not found: plain crouch" }).print();
    let (mut imu_reads, mut imu_errors) = (0u64, 0u64);
    let (mut gyro, mut accel) = ([0f32; 3], [0f32; 3]);

    let start = now_ns();
    let mut next = start;
    let (mut sent, mut cycles) = (0u64, 0u64);
    let cycles_total = seconds * 200;
    while cycles < cycles_total {
        if let Some(fd) = imu {
            match imu_read(fd) {
                Some((g, a)) => { gyro = g; accel = a; imu_reads += 1 }
                None => { gyro = [0.0; 3]; imu_errors += 1 }
            }
        }
        // the commands: struct can_frame (id, length, pad, data). The ankles (left leg 0x05 pitch,
        // 0x06 roll; right leg 0x0B, 0x0C) lean against the body's rotation; the right leg's pitch
        // axis is mirrored.
        for m in motors[..nm].iter() {
            let mut f = [0u8; 16];
            f[..4].copy_from_slice(&m.id.to_ne_bytes());
            f[4] = 8;
            let data = match (imu, m.id) {
                (Some(_), 0x05) => nudge(&m.data, GYRO_DAMPING * gyro[1]),
                (Some(_), 0x0b) => nudge(&m.data, -GYRO_DAMPING * gyro[1]),
                (Some(_), 0x06 | 0x0c) => nudge(&m.data, GYRO_DAMPING * gyro[0]),
                _ => m.data,
            };
            f[8..].copy_from_slice(&data);
            if unsafe { sys(SYS_SENDTO, buses[m.bus].fd, f.as_ptr() as usize, 16, 0, 0, 0) } == 16 { sent += 1 }
        }
        cycles += 1;
        next += PERIOD_NS;
        sleep_until(next);
        // the replies that came meanwhile (ENCOS type 1: byte 0 is 0x20 | error)
        for (bi, b) in buses[..nb].iter().enumerate() {
            loop {
                let mut f = [0u8; 16];
                if unsafe { sys(SYS_RECVFROM, b.fd, f.as_mut_ptr() as usize, 16, MSG_DONTWAIT, 0, 0) } != 16 { break }
                let id = u32::from_ne_bytes([f[0], f[1], f[2], f[3]]) & 0x7ff;
                if let Some(m) = motors[..nm].iter_mut().find(|m| m.bus == bi && m.id == id) {
                    m.replies += 1;
                    m.last = cycles;
                    if f[8] >> 5 != 1 || f[8] & 0x1f != 0 { m.errors += 1 }
                }
            }
        }
        if cycles % 200 == 0 {
            let replies: u64 = motors[..nm].iter().map(|m| m.replies).sum();
            let silent = motors[..nm].iter().filter(|m| m.last + 2 < cycles).count();
            let mut o = Out::new();
            o.s("standstill: t=").n(cycles / 200).s(" s sent=").n(sent).s(" replies=").n(replies).s(" silent=").n(silent as u64);
            if imu.is_some() {
                o.s(" gyro=");
                for (i, v) in gyro.iter().enumerate() { if i > 0 { o.s(","); } milli(&mut o, *v); }
                o.s(" accel=");
                for (i, v) in accel.iter().enumerate() { if i > 0 { o.s(","); } milli(&mut o, *v); }
            }
            o.print();
        }
    }
    let replies: u64 = motors[..nm].iter().map(|m| m.replies).sum();
    let errors: u64 = motors[..nm].iter().map(|m| m.errors).sum();
    let missing = motors[..nm].iter().filter(|m| m.replies == 0).count();
    Out::new().s("STANDSTILL_DONE sent=").n(sent).s(" replies=").n(replies).s(" missing=").n(missing as u64).s(" errors=").n(errors).s(" imu_reads=").n(imu_reads).s(" imu_errors=").n(imu_errors).print();
    exit(0)
}

#[panic_handler]
fn panic(_: &core::panic::PanicInfo) -> ! { die("panic") }

// What the compiler calls for copies and compares when there is no libc (volatile, so the loops
// are not turned back into calls to themselves).
#[unsafe(no_mangle)]
pub unsafe extern "C" fn memcpy(d: *mut u8, s: *const u8, n: usize) -> *mut u8 {
    for i in 0..n { unsafe { core::ptr::write_volatile(d.add(i), *s.add(i)) } }
    d
}
#[unsafe(no_mangle)]
pub unsafe extern "C" fn memmove(d: *mut u8, s: *const u8, n: usize) -> *mut u8 {
    if (d as usize) < (s as usize) { unsafe { memcpy(d, s, n) } } else {
        for i in (0..n).rev() { unsafe { core::ptr::write_volatile(d.add(i), *s.add(i)) } }
        d
    }
}
#[unsafe(no_mangle)]
pub unsafe extern "C" fn memset(d: *mut u8, c: i32, n: usize) -> *mut u8 {
    for i in 0..n { unsafe { core::ptr::write_volatile(d.add(i), c as u8) } }
    d
}
#[unsafe(no_mangle)]
pub unsafe extern "C" fn memcmp(a: *const u8, b: *const u8, n: usize) -> i32 {
    for i in 0..n {
        let (x, y) = unsafe { (core::ptr::read_volatile(a.add(i)), core::ptr::read_volatile(b.add(i))) };
        if x != y { return x as i32 - y as i32 }
    }
    0
}
#[unsafe(no_mangle)]
pub unsafe extern "C" fn bcmp(a: *const u8, b: *const u8, n: usize) -> i32 { unsafe { memcmp(a, b, n) } }
/// (panic=abort: never called; core's objects still name it)
#[unsafe(no_mangle)]
pub extern "C" fn rust_eh_personality() {}
