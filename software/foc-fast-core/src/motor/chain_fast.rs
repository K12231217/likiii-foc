//! 20 kHz 快环纯状态转移：`Sense → Clarke → Park → CurrentLoop → InvPark → SVPWM`。

use contracts::motor::protocol_safety::ActiveCalibration;
use contracts::motor::protocol_types::{ClampedModulation, DqTarget, DqVolts, PhaseCurrent};

use crate::motor::chain_current::{CurrentLoop, MotorParams};
use crate::motor::chain_foc::{clarke, inverse_park_with, park_with, sin_cos, Dq, SinCos};
use crate::motor::chain_sense::{currents, SenseParams};
use crate::motor::chain_svpwm::{
    apply_deadtime_comp, normalize_volts_with_inv, space_vector_pwm, DeadtimeCompConfig,
    DeadtimeCompState,
};

/// 20 kHz 单拍纯输入快照。
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FastInput {
    pub code: [u16; 3],
    pub theta_e_rad: f32,
    pub omega_e_rad_s: f32,
    pub target: DqTarget,
    pub vbus_v: f32,
    /// 预计算 `1.0 / vbus_v`，热路径不做除法。
    pub inv_vbus: f32,
    pub dt_s: f32,
}

/// 20 kHz 单拍纯输出。
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FastOutput {
    pub duty: [ClampedModulation; 3],
    pub i_dq: Dq,
    pub v_dq: DqVolts,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FastLoop {
    sense: SenseParams,
    current: CurrentLoop,
    deadtime: DeadtimeCompState,
    calib_generation: u32,
}

impl FastLoop {
    pub fn new(sense: SenseParams, motor: MotorParams, bandwidth_rad_s: f32) -> Option<Self> {
        let current = CurrentLoop::new(motor, bandwidth_rad_s)?;
        Some(Self {
            sense,
            current,
            deadtime: DeadtimeCompState::default(),
            calib_generation: 0,
        })
    }
    pub fn reset(&mut self) {
        self.current.reset();
        self.deadtime = DeadtimeCompState::default();
    }
    #[cfg_attr(target_arch = "arm", link_section = ".ccmram.text")]
    pub fn set_calibration(&mut self, cal: &ActiveCalibration) {
        self.sense = SenseParams::from_active_calibration(cal);
        self.calib_generation = if cal.is_valid() && cal.generation > 0 {
            cal.generation
        } else {
            0
        };
    }
    /// 已应用到本控制器的有效标定代次；`0` 表示未标定或标定无效。
    pub fn calibration_generation(&self) -> u32 {
        self.calib_generation
    }
    pub fn sense(&self) -> SenseParams {
        self.sense
    }
    /// 自行计算本拍 `sin_cos`，再转调 [`Self::step_with_frame`]。
    #[cfg_attr(target_arch = "arm", link_section = ".ccmram.text")]
    #[inline]
    pub fn step(&mut self, input: FastInput) -> Option<FastOutput> {
        let (sin, cos) = sin_cos(input.theta_e_rad);
        self.step_with_frame(input, SinCos { sin, cos })
    }
    /// 复用调用方预算好（ADC 转换窗内）的同拍 `SinCos`；数学序列与 [`Self::step`] 逐位一致。
    #[cfg_attr(target_arch = "arm", link_section = ".ccmram.text")]
    #[inline]
    pub fn step_with_frame(&mut self, input: FastInput, frame: SinCos) -> Option<FastOutput> {
        self.step_with_frame_mode(input, frame, None)
    }
    /// 同拍 `SinCos` 入口，并在最后一拍占空比上应用标定门控死区补偿。
    #[cfg_attr(target_arch = "arm", link_section = ".ccmram.text")]
    #[inline]
    pub fn step_with_frame_deadtime(
        &mut self,
        input: FastInput,
        frame: SinCos,
        dt_cfg: DeadtimeCompConfig,
        calib_converged: bool,
    ) -> Option<FastOutput> {
        self.step_with_frame_mode(input, frame, Some((dt_cfg, calib_converged)))
    }
    #[cfg_attr(target_arch = "arm", link_section = ".ccmram.text")]
    #[inline]
    fn step_with_frame_mode(
        &mut self,
        input: FastInput,
        frame: SinCos,
        deadtime: Option<(DeadtimeCompConfig, bool)>,
    ) -> Option<FastOutput> {
        let phase_i = currents(&self.sense, input.code);
        let i_ab = clarke(phase_i);
        let i_dq = park_with(frame, i_ab);
        let v_dq = self.current.current_loop(
            i_dq,
            input.target,
            input.omega_e_rad_s,
            input.vbus_v,
            input.dt_s,
        );
        let v_ab = inverse_park_with(frame, v_dq.d_v, v_dq.q_v);
        let Some((m_alpha, m_beta)) =
            normalize_volts_with_inv(v_ab.alpha_v, v_ab.beta_v, input.inv_vbus)
        else {
            self.reset();
            return None;
        };
        let mut duty = space_vector_pwm(m_alpha, m_beta);
        if let Some((cfg, converged)) = deadtime {
            let [ia, ib, ic] = [phase_i.a_amps, phase_i.b_amps, phase_i.c_amps];
            let i_cm = (ia + ib + ic) * (1.0 / 3.0);
            let balanced = PhaseCurrent {
                a_amps: ia - i_cm,
                b_amps: ib - i_cm,
                c_amps: ic - i_cm,
            };
            duty = apply_deadtime_comp(duty, balanced, cfg, &mut self.deadtime, converged);
        }
        Some(FastOutput { duty, i_dq, v_dq })
    }
}

#[cfg(test)]
mod tests;
