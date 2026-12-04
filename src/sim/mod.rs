//! Actuator electromechanical analytics, exact gearbox kinematics, and closed-loop ODE testbench.
//!
//! ## Locked Electrical & Thermal Convention (3-Phase Y-Connected FOC under Linear SVPWM)
//! All modules in `sim` consume the single convention defined on [`crate::design::MotorParams`]:
//! - Peak phase voltage ceiling: $V_{\text{ph,pk,max}} = V_{\text{bus}} / \sqrt{3}$.
//! - Torque & back-EMF constants: $K_t = \frac{60}{2\pi}\frac{\sqrt{3}}{2 K_v}$, $K_e^{\text{ph,pk}} = \frac{2}{3} K_t$.
//! - Voltage-limited q-axis current solves $(R_{\text{ph}}(T) I_q + K_e^{\text{ph,pk}}\omega_m)^2 + (p\omega_m L_{\text{ph}} I_q)^2 \le (V_{\text{bus}}/\sqrt{3})^2$.
//! - Copper loss $P_{\text{cu}}(T) = \frac{3}{2} I_q^2 R_{\text{ph}}(T)$ with $R_{\text{ph}}(T) = R_{20}(1 + 0.00393(T - 20))$.

pub mod analytics;
pub mod kinematics;
pub mod testbench;

pub use analytics::{
    PerformanceSummary, TorqueSpeedPoint, analyze_performance, analyze_performance_with_report,
};
pub use kinematics::{
    AssemblyPose, OrbitingElementPose, motor_angle_for_output_angle, sample_reset_pose,
    solve_assembly_kinematics,
};
pub use testbench::{SimSample, TestbenchMode, TestbenchState};
