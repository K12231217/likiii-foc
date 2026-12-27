mod align;
mod frame;
mod monitor;
#[cfg(test)]
mod tests;

pub use self::align::{
    check_return, classify_align_sample, AlignEstimate, AlignFault, AlignSample, HoldTracker,
    SweepEstimator, ALIGN_SEGMENT_COUNT,
};
pub use self::frame::{angle_rad, parse, Frame, FrameError};
pub use self::monitor::{
    jump_limit_lsb, AngleOutcome, EncoderMonitor, EncoderParams, Fault, Health,
};
