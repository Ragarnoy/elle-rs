//! Host tests for the RPC frame reassembly.
//!
//!   cargo test -p elle-control --target x86_64-unknown-linux-gnu --test frame_buf

use elle_control::frame_buf::{FrameBuf, FrameTooLarge};

fn feed<const N: usize>(fb: &mut FrameBuf<N>, bytes: &[u8]) {
    let spare = fb.spare();
    spare[..bytes.len()].copy_from_slice(bytes);
    fb.commit(bytes.len());
}

#[test]
fn two_frames_in_one_read_both_come_out() {
    let mut fb = FrameBuf::<64>::new();
    let mut out = [0u8; 16];
    feed(&mut fb, &[1, 2, 3, 0, 4, 5, 0]);
    assert_eq!(fb.pop_frame(&mut out), Some(Ok(3)));
    assert_eq!(&out[..3], &[1, 2, 3]);
    // The second frame is available with no further input.
    assert_eq!(fb.pop_frame(&mut out), Some(Ok(2)));
    assert_eq!(&out[..2], &[4, 5]);
    assert_eq!(fb.pop_frame(&mut out), None);
}

#[test]
fn stranded_frame_is_not_merged_with_the_next() {
    let mut fb = FrameBuf::<64>::new();
    let mut out = [0u8; 16];
    feed(&mut fb, &[1, 0, 2, 0]);
    assert_eq!(fb.pop_frame(&mut out), Some(Ok(1)));
    feed(&mut fb, &[3, 0]);
    assert_eq!(fb.pop_frame(&mut out), Some(Ok(1)));
    assert_eq!(out[0], 2);
    assert_eq!(fb.pop_frame(&mut out), Some(Ok(1)));
    assert_eq!(out[0], 3);
}

#[test]
fn partial_frame_waits_for_its_delimiter() {
    let mut fb = FrameBuf::<64>::new();
    let mut out = [0u8; 16];
    feed(&mut fb, &[7, 8]);
    assert_eq!(fb.pop_frame(&mut out), None);
    feed(&mut fb, &[9, 0]);
    assert_eq!(fb.pop_frame(&mut out), Some(Ok(3)));
    assert_eq!(&out[..3], &[7, 8, 9]);
}

#[test]
fn oversized_frame_is_dropped_and_the_next_survives() {
    let mut fb = FrameBuf::<64>::new();
    let mut out = [0u8; 2];
    feed(&mut fb, &[1, 2, 3, 4, 0, 5, 0]);
    assert_eq!(fb.pop_frame(&mut out), Some(Err(FrameTooLarge)));
    assert_eq!(fb.pop_frame(&mut out), Some(Ok(1)));
    assert_eq!(out[0], 5);
}

#[test]
fn full_buffer_without_delimiter_is_stuck() {
    let mut fb = FrameBuf::<4>::new();
    feed(&mut fb, &[1, 2, 3, 4]);
    assert!(fb.is_stuck());
    fb.clear();
    assert!(!fb.is_stuck());
    assert_eq!(fb.spare().len(), 4);
}
