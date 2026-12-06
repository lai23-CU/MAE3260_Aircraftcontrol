<script>
MathJax = {
  tex: {
    inlineMath: [['$', '$'], ['\\(', '\\)']],
    displayMath: [['$$', '$$'], ['\\[', '\\]']]
  }
};
</script>

<script async
  src="https://cdn.jsdelivr.net/npm/mathjax@3/es5/tex-mml-chtml.js">
</script>

# Pitch Perfect: Aircraft Pitch Dynamics and Control

**Cornell University | MAE 3260: System Dynamics | Fall 2026**

**Project Type:** Engineering Modeling and Control Systems  
**My Role:** System Modeling and Mathematical Derivation  
**Team Size:** 4

---

## Project Overview

This project investigates aircraft pitch dynamics and the application of feedback control to improve aircraft stability, reference tracking, and disturbance rejection.

Using a simplified second-order linear model, our team derived the governing differential equations, developed a state-space representation, and analyzed the aircraft's response under open-loop and closed-loop conditions.

We explored how proportional (P) and proportional-derivative (PD) controllers influence aircraft performance, including damping, overshoot, settling time, and steady-state error.

## Project Objectives

- Develop a mathematical model of aircraft pitch dynamics.
- Derive governing differential equations from rotational mechanics.
- Represent the system using state-space equations and transfer functions.
- Evaluate open-loop stability and transient response.
- Investigate proportional and proportional-derivative control strategies.
- Analyze the effectiveness of feedback control in rejecting external disturbances.

---

## My Contributions

My primary responsibility was developing the mathematical model of the aircraft's pitch dynamics, which served as the foundation for the team's subsequent stability and control analyses.

My contributions included:

- Identifying relevant physical variables, aerodynamic parameters, system inputs, and outputs.
- Establishing modeling assumptions to simplify aircraft longitudinal dynamics.
- Developing a schematic illustrating aircraft pitch motion.
- Applying Newton's second law for rotational motion.
- Deriving the governing differential equations.
- Developing the state-space representation.
- Establishing the relationship between elevator deflection and aircraft pitch angle.
- Connecting the physical aircraft model to a mathematical framework suitable for feedback control analysis.

---

## 1. System Modeling

### Aircraft Pitch Dynamics

![Aircraft Pitch Dynamics](Aircraft%20Pitch%20Dynamics.png)

*Aircraft pitch dynamics illustrating pitch angle, pitch angular velocity, elevator deflection, and the center of gravity.*

Aircraft pitch refers to the rotational motion of an aircraft about its lateral axis. Elevator deflection generates an aerodynamic pitching moment, allowing the aircraft to adjust its orientation.

The system was modeled using elevator deflection as the input and aircraft pitch angle as the output.

### System Variables and Parameters

| Variable | Description | Units |
|---|---|---|
| $\theta$ | Aircraft pitch angle | rad |
| $\delta_e$ | Elevator deflection angle | rad |
| $q$ | Pitch angular velocity | rad/s |
| $\alpha$ | Angle of attack | rad |
| $I_{yy}$ | Mass moment of inertia about the pitch axis | kg·m² |
| $M$ | Net pitching moment about the center of gravity | N·m |
| $M_\alpha$ | Pitching moment derivative with respect to angle of attack | N·m/rad |
| $M_q$ | Pitching moment derivative with respect to pitch rate | N·m·s/rad |
| $M_{\delta_e}$ | Pitching moment derivative with respect to elevator deflection | N·m/rad |

### System Input and Output

**Input:** Elevator deflection angle

$$
u(t)=\delta_e(t)
$$

**Output:** Aircraft pitch angle

$$
y(t)=\theta(t)
$$

### Modeling Assumptions

To develop a simplified linear model, the following assumptions were made:

- The aircraft behaves as a rigid body.
- Only longitudinal motion is considered.
- Roll and yaw dynamics are neglected.
- The aircraft operates near a steady, trimmed flight condition.
- Small perturbations allow linearization of the governing equations.
- Aircraft mass and moment of inertia remain constant.
- Forward airspeed remains approximately constant.
- Elevator actuator dynamics are neglected.
- The flight-path angle remains approximately constant, allowing the angle-of-attack perturbation to be approximated by the pitch angle perturbation.

$$
\alpha \approx \theta
$$

### Governing Differential Equations

Newton's second law for rotational motion:

$$
\sum M_{CG}=I_{yy}\ddot{\theta}
$$

Pitch angular velocity:

$$
q=\dot{\theta}
$$

Substituting pitch angular velocity:

$$
I_{yy}\dot{q}=M
$$

The pitching moment is linearized about the trimmed flight condition:

$$
M=M_\alpha\alpha+M_q q+M_{\delta_e}\delta_e
$$

Substituting the linearized pitching moment:

$$
I_{yy}\dot{q}=M_\alpha\alpha+M_q q+M_{\delta_e}\delta_e
$$

Rearranging for pitch angular acceleration:

$$
\dot{q}=\frac{M_\alpha}{I_{yy}}\alpha+\frac{M_q}{I_{yy}}q+\frac{M_{\delta_e}}{I_{yy}}\delta_e
$$

Applying the constant flight-path angle approximation results in two coupled first-order differential equations:

$$
\dot{\theta}=q
$$

$$
\dot{q}=\frac{M_\alpha}{I_{yy}}\theta+\frac{M_q}{I_{yy}}q+\frac{M_{\delta_e}}{I_{yy}}\delta_e
$$

These equations describe how elevator deflection influences aircraft pitch angle and pitch angular velocity.

### State-Space Representation

The state vector consists of pitch angle and pitch angular velocity:

$$
x=\begin{bmatrix}
\theta\\
q
\end{bmatrix}
$$

The standard state-space representation is:

$$
\dot{x}=Ax+Bu
$$

$$
y=Cx+Du
$$

The corresponding state-space matrices are:

$$
A=\begin{bmatrix}
0 & 1\\
\frac{M_\alpha}{I_{yy}} & \frac{M_q}{I_{yy}}
\end{bmatrix}
$$

$$
B=\begin{bmatrix}
0\\
\frac{M_{\delta_e}}{I_{yy}}
\end{bmatrix}
$$

$$
C=\begin{bmatrix}
1 & 0
\end{bmatrix}
$$

$$
D=0
$$

The output matrix selects the pitch angle from the state vector. The direct feedthrough matrix is zero because elevator deflection does not instantaneously change aircraft pitch angle.

### Transfer Function

The transfer function relates elevator deflection to aircraft pitch angle:

$$
P(s)=\frac{\Theta(s)}{\Delta_e(s)}
$$

Using the state-space representation:

$$
P(s)=C(sI-A)^{-1}B+D
$$

The resulting model represents aircraft pitch dynamics as a second-order linear system and provides the foundation for open-loop analysis, feedback control design, and disturbance rejection.

---

## 2. Open-Loop Analysis

The team investigated the natural response of the aircraft without feedback control.

### Open-Loop Transfer Function

Combining the governing differential equations produces:

$$
\ddot{\theta}=\frac{M_\alpha}{I_{yy}}\theta+\frac{M_q}{I_{yy}}\dot{\theta}+\frac{M_{\delta_e}}{I_{yy}}\delta_e
$$

Applying the Laplace transform with zero initial conditions:

$$
P(s)=\frac{M_{\delta_e}/I_{yy}}{s^2-\frac{M_q}{I_{yy}}s-\frac{M_\alpha}{I_{yy}}}
$$

For convenience, the transfer function can be expressed as:

$$
P(s)=\frac{b}{s^2+a_1s+a_0}
$$

where

$$
a_0=-\frac{M_\alpha}{I_{yy}}
$$

$$
a_1=-\frac{M_q}{I_{yy}}
$$

$$
b=\frac{M_{\delta_e}}{I_{yy}}
$$

### Stability Analysis

For a conventional, statically stable fixed-wing aircraft, the following parameter conditions were assumed:

| Parameter | Condition | Physical Interpretation |
|---|---|---|
| $I_{yy}$ | Positive | Resistance to angular acceleration |
| $M_\alpha$ | Negative | Restoring pitching moment |
| $M_q$ | Negative | Aerodynamic pitch damping |
| $M_{\delta_e}$ | Negative | Elevator deflection produces an opposing pitching moment under the chosen convention |

Under these assumptions, both coefficients of the characteristic polynomial are positive, placing the system poles in the left half of the complex plane.

The simplified open-loop system is therefore asymptotically stable.

### Natural Frequency and Damping Ratio

The natural frequency is:

$$
\omega_n=\sqrt{-\frac{M_\alpha}{I_{yy}}}
$$

The damping ratio is:

$$
\zeta=\frac{-M_q}{2\sqrt{-I_{yy}M_\alpha}}
$$

The DC gain is:

$$
K=-\frac{M_{\delta_e}}{M_\alpha}
$$

### Transient Response

For an underdamped second-order system, the following relationships characterize the aircraft's response:

**Approximate rise time:**

$$
t_r\approx\frac{1.8}{\omega_n}
$$

**Approximate settling time using the report's five-time-constant convention:**

$$
t_s\approx\frac{5}{\zeta\omega_n}
$$

**Maximum fractional overshoot:**

$$
M_p=e^{-\frac{\pi\zeta}{\sqrt{1-\zeta^2}}}
$$

### Key Observations

- Greater pitch inertia slows the aircraft's response.
- Stronger restoring moments increase natural frequency.
- Greater aerodynamic damping reduces oscillations and overshoot.
- A lightly damped aircraft may exhibit resonance near its natural frequency.
- Open-loop stability alone does not guarantee accurate reference tracking or effective disturbance rejection.

---

## 3. Feedback Control Design

Although the open-loop aircraft model is stable, feedback control provides additional flexibility in regulating pitch motion and improving system performance.

The team investigated proportional (P) and proportional-derivative (PD) control strategies.

### Feedback Control Block Diagram

![Feedback Control Block Diagram](Feedback%20Control%20Block%20Diagram.png)

*Closed-loop aircraft pitch control system incorporating proportional feedback, pitch-rate feedback, and an external disturbance.*

The feedback system consists of:

- An outer loop that compares the desired pitch angle with the measured pitch angle.
- An inner loop that uses pitch angular velocity to provide additional damping.

The tracking error is:

$$
e=\theta_{ref}-\theta
$$

The PD control law is:

$$
\delta_e=K_p(\theta_{ref}-\theta)-K_dq
$$

where:

- $K_p$ is the proportional gain.
- $K_d$ is the derivative gain.
- $\theta_{ref}$ is the desired pitch angle.
- $q$ is the measured pitch angular velocity.

### Closed-Loop Transfer Function

$$
T(s)=\frac{\Theta(s)}{\Theta_{ref}(s)}
$$

$$
T(s)=\frac{bK_p}{s^2+(a_1+bK_d)s+(a_0+bK_p)}
$$

Under the chosen elevator deflection convention, the plant coefficient $b$ is negative. Therefore, negative controller gains are selected to increase effective stiffness and damping.

### Proportional Control

For proportional control:

$$
K_d=0
$$

The characteristic equation becomes:

$$
s^2+a_1s+(a_0+bK_p)=0
$$

The corresponding natural frequency and damping ratio are:

$$
\omega_n=\sqrt{a_0+bK_p}
$$

$$
\zeta=\frac{a_1}{2\sqrt{a_0+bK_p}}
$$

Proportional control increases effective pitch stiffness and reduces steady-state tracking error as $bK_p$ increases. However, it does not directly increase damping and may increase overshoot.

### Proportional-Derivative Control

The PD controller introduces an additional damping term into the characteristic equation:

$$
s^2+(a_1+bK_d)s+(a_0+bK_p)=0
$$

The natural frequency is:

$$
\omega_n=\sqrt{a_0+bK_p}
$$

The damping ratio is:

$$
\zeta=\frac{a_1+bK_d}{2\sqrt{a_0+bK_p}}
$$

The closed-loop stability conditions are:

$$
a_1+bK_d>0
$$

$$
a_0+bK_p>0
$$

Unlike proportional control alone, PD control allows effective stiffness and damping to be adjusted independently through appropriate gain selection.

### Controller Comparison

| Performance Characteristic | Open Loop | P Control | PD Control |
|---|---|---|---|
| Pitch-angle reference tracking | No feedback | Improved | Improved |
| Adjustable effective stiffness | No | Yes | Yes |
| Adjustable damping | No | No | Yes |
| Overshoot regulation | Limited | Limited | Greater flexibility |
| Disturbance rejection | No corrective feedback | Improved | Improved |
| Steady-state error | Not actively corrected | Reduced | Reduced |

### Steady-State Tracking Error

For a unit-step reference input and a stable closed-loop system:

$$
e_{ss}=1-T(0)
$$

$$
e_{ss}=\frac{a_0}{a_0+bK_p}
$$

Increasing proportional action reduces steady-state tracking error. However, PD control alone cannot completely eliminate steady-state error for this model.

---

## 4. Disturbance Rejection

Aircraft may experience external disturbances that cause deviations from their desired pitch angle.

To investigate disturbance rejection, the team modeled an external disturbance as an additional elevator deflection entering the aircraft plant.

A constant step disturbance of 0.02 rad was considered:

$$
d=0.02\text{ rad}
$$

The reference pitch angle was held at zero to isolate the disturbance response.

The resulting closed-loop differential equation is:

$$
\ddot{\theta}+(a_1+bK_d)\dot{\theta}+(a_0+bK_p)\theta=bd
$$

The steady-state pitch deviation is:

$$
\theta_{ss}=\frac{bd}{a_0+bK_p}
$$

Compared with the open-loop disturbance response, feedback reduces the steady-state deviation by a factor of:

$$
1+\frac{bK_p}{a_0}
$$

### Key Observations

- Proportional feedback reduces steady-state pitch deviation caused by a constant disturbance.
- Derivative feedback influences the transient disturbance response by adjusting damping.
- Derivative feedback does not change the steady-state offset because pitch angular velocity approaches zero.
- PD control reduces, but does not completely eliminate, the effects of constant disturbances.

---

## 5. Key Findings

| Analysis | Finding |
|---|---|
| System Modeling | Aircraft pitch dynamics can be approximated using a second-order linear model near trimmed flight. |
| Open-Loop Stability | The system is asymptotically stable under the assumed aerodynamic parameter conditions. |
| Proportional Control | Improves reference tracking and increases effective pitch stiffness. |
| PD Control | Provides additional flexibility in regulating damping, overshoot, and transient response. |
| Disturbance Rejection | Feedback reduces steady-state pitch deviations caused by constant external disturbances. |
| Steady-State Error | PD control alone cannot completely eliminate steady-state tracking error. |

---

## 6. Engineering Skills and Concepts Applied

### Mathematical Modeling

- Ordinary differential equations (ODEs)
- Newtonian rotational mechanics
- Dynamic system modeling
- Linearization
- State-space representation
- Laplace transforms
- Transfer function derivation

### Dynamic System Analysis

- Second-order system dynamics
- Characteristic equations
- Pole and stability analysis
- Natural frequency and damping ratio
- Transient response
- Frequency response
- Steady-state response

### Control Systems Engineering

- Feedback control
- Block diagram development
- Proportional control
- Proportional-derivative control
- Controller gain selection
- Reference tracking
- Disturbance rejection

### Professional Skills

- Technical documentation
- Engineering problem-solving
- Mathematical communication
- Collaborative engineering analysis
- Systems-level thinking

---

## 7. Model Limitations and Future Improvements

The simplified model captures fundamental aircraft pitch behavior but does not represent the complete dynamics of an aircraft.

Model limitations include:

- Neglecting roll and yaw dynamics.
- Assuming constant forward airspeed and flight-path angle.
- Restricting the analysis to small perturbations near trimmed flight.
- Neglecting elevator actuator dynamics.
- Using a symbolic model rather than aircraft-specific numerical parameters.

Potential future improvements include:

- Incorporating additional longitudinal aircraft states.
- Using aircraft-specific aerodynamic coefficients.
- Simulating open-loop and closed-loop responses in MATLAB or Simulink.
- Optimizing controller gains against numerical performance requirements.
- Investigating integral control to reduce steady-state error.
- Validating the model against experimental or flight data.

---

## 8. Conclusion

This project demonstrated how physical engineering principles can be translated into mathematical models for dynamic system analysis and feedback control design.

By developing the governing differential equations and state-space representation, I established the mathematical foundation used by our team to investigate aircraft stability, transient response, reference tracking, and disturbance rejection.

The analysis demonstrated that proportional control improves reference tracking, while proportional-derivative control provides additional flexibility in adjusting damping and transient response.

Through this project, I strengthened my understanding of system dynamics, mathematical modeling, and the application of control theory to real-world engineering systems.

---

## Project Team

| Team Member | Primary Responsibility |
|---|---|
| Lisa Iizuka | System Modeling |
| Josie Chong | Open-Loop Analysis |
| Constance Argenson | Feedback Control |
| Olivia Polsky | Disturbance Rejection |

---

## References

- [Cornell University — Aircraft Dynamic Stability](https://courses.cit.cornell.edu/mae5070/DynamicStability.pdf)
- [Cornell University — MAE 5070 Flight Dynamics Lecture Materials](https://courses.cit.cornell.edu/mae5070/mae5070lecture.html)
- [University of Michigan — Aircraft Pitch: System Modeling](https://ctms.engin.umich.edu/CTMS/?example=AircraftPitch&section=SystemModeling)
- [University of Michigan — Aircraft Pitch: PID Controller Design](https://ctms.engin.umich.edu/CTMS/?example=AircraftPitch&section=ControlPID)
- Cornell University — MAE 3260 System Dynamics Lecture Notes

---

*Completed as part of MAE 3260: System Dynamics at Cornell University, Fall 2026.*
