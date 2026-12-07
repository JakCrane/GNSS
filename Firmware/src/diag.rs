//! Crash and stack diagnostics.
//!
//! - Stack high-water mark: `paint_stack` (first thing in main) fills the unused stack with
//!   a pattern; `stack_free` finds how much of it was never touched. The stack sits between
//!   the end of .bss and the top of AXI SRAM and grows down into .bss with no guard, so an
//!   overflow silently corrupts statics: this shows how close it gets
//!   ($PGNSS,LOOP's last field, and "stack:" at connect).
//! - Crash record: a panic or HardFault writes what happened into the DTCM (it survives a
//!   reset, unlike AXI SRAM, see commands/dfu.rs) and resets; the next boot reports it once
//!   at connect ("crash: ..."), with the PC to look up with addr2line.

use core::fmt::Write;
use core::ptr::{addr_of, read_volatile, write_volatile};
use heapless::String;

/// Crash record: 16 words below the DFU flag at the top of the DTCM.
const REC: *mut u32 = 0x2001_FF80 as *mut u32;
const MAGIC: u32 = 0xC0DE_DEAD;
const KIND_PANIC: u32 = 1;
const KIND_FAULT: u32 = 2;
// words: 0 magic, 1 kind, 2 pc, 3 lr, 4 CFSR, 5 HFSR, 6 fault address, 7 line,
//        8..15 file name (last 32 bytes)

const PAINT: u32 = 0x5AC5_5AC5;

unsafe extern "C" {
    static __ebss: u32;
    static _stack_start: u32;
}

fn stack_bottom() -> usize { addr_of!(__ebss) as usize }

/// Stack size in bytes (end of .bss to the top of RAM).
pub fn stack_size() -> usize { addr_of!(_stack_start) as usize - stack_bottom() }

/// Fill the unused stack with PAINT, up to a little below the current stack pointer.
/// Call first in main, before interrupts.
pub fn paint_stack() {
    let sp = cortex_m::register::msp::read() as usize;
    let mut p = (stack_bottom() + 3) & !3;
    while p + 256 < sp {
        unsafe { write_volatile(p as *mut u32, PAINT) };
        p += 4;
    }
}

/// Bytes of stack never used since boot.
pub fn stack_free() -> usize {
    let base = (stack_bottom() + 3) & !3;
    let mut p = base;
    while p < base + stack_size() && unsafe { read_volatile(p as *const u32) } == PAINT {
        p += 4;
    }
    p - base
}

fn put(i: usize, v: u32) { unsafe { write_volatile(REC.add(i), v) } }
fn get(i: usize) -> u32 { unsafe { read_volatile(REC.add(i)) } }

fn record(kind: u32, pc: u32, lr: u32, line: u32, file: &str) {
    let scb = 0xE000_ED00 as *const u32;
    let (cfsr, hfsr, mmfar, bfar) = unsafe {
        (read_volatile(scb.add(0x28 / 4)), read_volatile(scb.add(0x2C / 4)),
         read_volatile(scb.add(0x34 / 4)), read_volatile(scb.add(0x38 / 4)))
    };
    put(1, kind);
    put(2, pc);
    put(3, lr);
    put(4, cfsr);
    put(5, hfsr);
    put(6, if cfsr & 0x80 != 0 { mmfar } else if cfsr & 0x8000 != 0 { bfar } else { 0 });
    put(7, line);
    let b = file.as_bytes();
    let b = &b[b.len().saturating_sub(32)..];
    for w in 0..8 {
        let mut v = 0u32;
        for k in 0..4 {
            v |= (*b.get(4 * w + k).unwrap_or(&0) as u32) << (8 * k);
        }
        put(8 + w, v);
    }
    put(0, MAGIC);
    cortex_m::asm::dsb();
}

/// Panic: record the location, reset.
pub fn on_panic(info: &core::panic::PanicInfo) -> ! {
    let (file, line) = info.location().map(|l| (l.file(), l.line())).unwrap_or(("?", 0));
    let lr = cortex_m::register::lr::read();
    record(KIND_PANIC, 0, lr, line, file);
    cortex_m::peripheral::SCB::sys_reset();
}

#[cortex_m_rt::exception]
unsafe fn HardFault(ef: &cortex_m_rt::ExceptionFrame) -> ! {
    record(KIND_FAULT, ef.pc(), ef.lr(), 0, "");
    cortex_m::peripheral::SCB::sys_reset();
}

/// At boot: the last crash, if one was recorded, as a line for the connect report (then
/// cleared, so it is reported for one boot only). Call once, early in main.
pub fn take_crash() -> Option<String<160>> {
    if get(0) != MAGIC { return None; }
    put(0, 0);
    let mut s: String<160> = String::new();
    match get(1) {
        KIND_PANIC => {
            let mut name = [0u8; 32];
            for w in 0..8 {
                name[4 * w..4 * w + 4].copy_from_slice(&get(8 + w).to_le_bytes());
            }
            let n = name.iter().position(|&c| c == 0).unwrap_or(32);
            let file = core::str::from_utf8(&name[..n]).unwrap_or("?");
            let _ = write!(s, "crash: last run PANICKED at {}:{} (lr {:08x})\r\n", file, get(7), get(3));
        }
        _ => {
            let _ = write!(s, "crash: last run HARD FAULT pc {:08x} lr {:08x} cfsr {:08x} hfsr {:08x} addr {:08x}\r\n",
                           get(2), get(3), get(4), get(5), get(6));
        }
    }
    Some(s)
}
