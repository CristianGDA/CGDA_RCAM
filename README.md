# NONLINEAR 6DOF TRIM, LINEARIZATION AND FLYING QUALITIES ASSESSMENT FOR THE GARTEUR RCAM

Flight dynamics toolkit for the twin engine Research Civil Aircraft Model (RCAM), which was developed by the Group for Aeronautical Research and Technology in Europe (GARTEUR[1, 2]).

> [!TIP]
> **RCAM background:** The derivation of the 6DoF equations of motion with the reference frames, and RCAM physical, geometric and aerodynamic parameters is detailed in [Chapter 2](thesis_extract/chapter_2_rcam_model.pdf) (in Spanish) of my thesis. The trim computation and numerical linearization algorithms (originally developed in MATLAB/Simulink) are documented in [Chapter 3](thesis_extract/chapter_3_trim_linearization.pdf) (in Spanish).

> [!TIP]
> If a PDF fails to load or appears blank in GitHub's web viewer, download the file to open it locally.

## OVERVIEW
This program computes and evaluates the aircraft dynamics in a steady, straight and level flight condition through the following implementations:

1. **Nonlinear 6DoF RCAM dynamics:** Implements the GARTEUR RCAM equations of motion including mass, inertia, and geometric parameters, aerodynamic forces and moments, and twin engine propulsion.
2. **Actuator and engine dynamics:** Models first order actuators and engine with position and rate saturations for control inputs ($\delta_a$, $\delta_e$, $\delta_r$, $\delta_{th1}$, $\delta_{th2}$).
3. **Trim solver:** Computes the steady state, straight and level flight condition via constrained numerical optimization (SLSQP).
4. **Numerical linearization:** Extracts decoupled longitudinal and lateral/directional state space matrices ($A$, $B$) via central finite differences.
5. **Flying qualities assessment:** Evaluates flight modes against **MIL-HDBK-1797A (Class III, Category B)** Level 1 criteria[3].
6. **Nonlinear time domain response:** Compares ideal (instantaneous) control inputs against modeled actuator and engine dynamics with rate and position limits under control surface and engine throttle doublet inputs.

## RESULTS

> ### TERMINAL INPUTS
Running "RCAM_main.py", the terminal will require two input to define the steady state, straight and level flight condition.

**Desired trim velocity $V_a$:** Because the RCAM aerodynamic model is defined for the approach envelope, valid trim airspeed range converges from `60 m/s` to `140 m/s` (near upper engine thrust saturation). 

**Initial altitude $h$:** Sets as initial altitude reference for time domain responses. From GARTEUR RCAM specification[1, 2], air density is assumed constant at standard sea level conditions ($\rho = 1.225\text{ kg/m}^3$) regardless of altitude.

> [!TIP]
> **Aircraft configuration:** Mass, inertia tensor, center of gravity position, geometric properties and others can be modified in `rcam_parameters.py` or reassigned on the parameter dataclass instance in `RCAM_main.py`. The complete parameter tables, ranges and limits of the RCAM are presented in [Chapter 2](thesis_extract/chapter_2_rcam_model.pdf) of my thesis.

The following nominal flight condition inputs are used for the results: 

(default CG position $X_{cg} = 0.23\bar{c}$, $Y_{cg} = 0.0\bar{c}$, $Z_{cg} = 0.10\bar{c}$):

- **Desired trim velocity $V_a$:** `85 m/s` 

- **Initial altitude $h$:** `1000 m`

---------------
>### CONSOLE OUTPUTS

#### 1. **Simulation Header & Summary**

Displays the aircraft information, selected flight condition, and the **MIL-HDBK-1797A** reference standard used for flying qualities evaluation.

<p align="center">
  <img src="img/summary.png" width="500" alt="Summary description">
</p>


#### 2. **Trim Condition Results** 

Two summary tables are shown: the steady state trim vector $x_0$ and the control input vector $u_e$ required to maintain trim condition. These vectors are computed via SLSQP, converging to a residual of $8.9467 \times 10^{-10}$

At the desired trim velocity $V_a = 85\text{m/s}$, straight and level is maintained with $\theta = \alpha = 0.3364^\circ$. It requires a elevator deflection of $\delta_e = -5.9689^\circ$, and symmetric throttle settings of $\delta_{th1} = \delta_{th2} = 4.5651^\circ$ which is within actuator limits.

> [!NOTE]
> These trim vectors ( $x_0$,  $u_e$) are used to initialize the nonlinear time domain simulation in steady state, straight and level flight condition. They are also used to linearize around the trim and for control system design.

<p align="center">
  <img src="img/trim_tables.png" width="500">
</p>

#### 3. **Decoupled linearized state space matrices ($A, B$)** 

Prints the linearized ($9 \times 9$) state matrix (reordered into decoupled longitudinal ($4 \times 4$) and lateral/directional ($5 \times 5$) submatrices) and ($9 \times 5$) control matrix via central finite differences. These matrices enable modal stability analysis and linear flight control system design.

<p align="center">
  <img src="img/matrices.png" width="500">
</p>



#### 4. **Dynamic Stability & Flying Qualities Assessment**
   
Summarizes the modal parameters for longitudinal and lateral/directional flight modes and evaluates Level 1 compliance against **MIL-HDBK-1797A** for Class III (Large, heavy, low to medium maneuverability aircraft transport), Category B (Cruise)[4].

> [!NOTE]
> **FLYING QUALITIES LEVELS:** From MIL-HDBK-1797, flying qualities are graded by pilot workload and mission effectiveness rather than strict stability.
> - **Level 1 (Satisfactory):** Flying qualities clearly adequate for the mission flight phase. Desired performance is achievable with no more than minimal pilot compensation.
> - **Level 2 (Acceptable):** Flying qualities adequate to accomplish the mission Flight Phase, but with some increase in pilot workload or degradation in mission effectiveness, or both.
> - **Level 3 (Controllable):** The aircraft can still be controlled safely, though pilot workload is excessive or mission effectiveness is inadequate, or both.

<p align="center">
  <img src="img/stability.png" width="500">
</p>

At this trim condition, all modes satisfy the evaluated Level 1 criteria, which confirms the dynamic stability for Category B flight phases without requiring stability augmentation.


#### 5. Nonlinear doublet response 
A selection menu allows plotting the nonlinear time domain responses to doublet input on each control surface or symmetric engine throttle. 

> [!TIP]
> Perturbation parameters such as amplitude, pulse width, and start time of the doublet input can be configured in `doublet_response.py`): 

<p align="center">
  <img src="img/plot_menu.png" width="500">
</p>

##### Longitudinal Example: Engine Throttle Doublet

The following plot shows the response to a symmetric **$\pm 3^\circ$ engine throttle doublet** applied around the trim engine throttle value ($\delta_{th1,2} = 4.5651^\circ \pm 3^\circ$), starting at $t = 10\text{ s}$ with a $5\text{ s}$ pulse duration per half cycle ($10\text{–}15\text{ s}$ positive pulse, $15\text{–}20\text{ s}$ negative pulse):

<p align="center">
  <img src="img/engine_doublet.png" width="600">
</p>

Three subplots are presented:

- **Top subplot (Control Input):** Compares the ideal doublet command (dashed) against the modeled engine doublet response (solid) implemented as a first order model (time constant, saturation and rate limits are defined in dataclass `rcam_parameters.py` )
- **Middle subplot (Attitude & Incidence):** Compares angle of attack ($\alpha$) and pitch attitude angle ($\theta$) for the ideal vs modeled engine doublet response. This plot illustrates short period transient followed by the phugoid oscillation.
- **Bottom subplot (Airspeed & Altitude):** Shows the phugoid energy exchange (kinetic and potential) between airspeed ($V$) and altitude ($h$) 

##### Lateral/Directional Example: Rudder Doublet
Applying a $\pm 3^\circ$ **rudder doublet** excites the coupled yaw–roll dynamics, showing the **Dutch roll** oscillation and the spiral mode:
<p align="center">
  <img src="img/rudder_doublet.png" width="600">
</p>

--------------
## Code Validation

To validate the fidelity of the nonlinear model, trim solver and numerical linearization, the decoupled state space matrices are validated against linear models presented in RCAM manual[2] Chapter 20, [(page 285–287)](references/validation_models.pdf).

The RCAM reference point from the manual requires te following:
To reproduce the reference operating point of the RCAM manual, uncomment the following which is the CoG update and validation call in `RCAM_main.py`:

```
    # -----------------------------------------------------------------------------------------------------------------------------
    # Uncomment to validate the linear model against RCAM linear model from documentation, Chapter. 20 (pp. 285-286)[2]
    # Note: requires Va = 80 m/s in terminal and setting the following parameters (CoG position):
    param_profile1.Xcg = 0.23*param_profile1.cbar
    param_profile1.Zcg = 0.0
    # -----------------------------------------------------------------------------------------------------------------------------
```

and

```
    # ------------------- Model validation ----------------
    # Validate linearized model against RCAM Documentation, Chapter. 20 (pp. 285-286) [2]
    validation_hdbk(A,B)
    # -----------------------------------------------------
```



Parameters:
- nominal mass: $m = 120{,}000\text{ kg}$
- X position of the Center of Gravity in Fb: $X_{cg} = 0.23\bar{c}$
- Y position of the Center of Gravity in Fb: $Y_{cg} = 0$
- Z position of the Center of Gravity in Fb: $Z_{cg} = 0$

Inputs:
- **Desired trim velocity $V_a$:** `80 m/s` 
- **Initial altitude $h$:** `1000 m`

The following results are obtain:


----------------

### Longitudinal State-Space Comparison ($A_{lg}, B_{lg}$)

State vector: $x_{lg} = [q,\ \theta,\ u,\ w]^T$ | Control vector: $u_{lg} = [\delta_e,\ \delta_{th1},\ \delta_{th2}]^T$ (reference groups symmetric throttle into $\delta_{TH}$).

| Computed (This Toolkit) | Reference (Magni et al. [2, p. 286]) |
| :---: | :---: |
| $A_{lg} = \begin{bmatrix} -0.9825 & 0.0000 & -0.0007 & -0.0161 \cr 1.0000 & 0.0000 & 0.0000 & 0.0000 \cr -2.1823 & -9.8031 & -0.0325 & 0.0737 \cr 77.3574 & -0.2765 & -0.2263 & -0.6681 \end{bmatrix}$ | $A_{lg} = \begin{bmatrix} -0.9825 & 0 & -0.0006 & -0.0161 \cr 1 & 0 & 0 & 0 \cr -2.1937 & -9.7758 & -0.0325 & 0.0743 \cr 77.3570 & -0.7675 & -0.2264 & -0.6684 \end{bmatrix}$ |
| $B_{lg} = \begin{bmatrix} -2.4379 & 0.2911 & 0.2911 \cr 0.0000 & 0.0000 & 0.0000 \cr 0.1828 & 9.8070 & 9.8070 \cr -6.4785 & 0.0000 & 0.0000 \end{bmatrix}$ | $B_{lg} = \begin{bmatrix} -2.4379 & 0.2912 \cr 0 & 0 \cr 0.1837 & 9.8100 \cr -6.4785 & 0 \end{bmatrix}$ |

### Lateral-Directional State-Space Comparison ($A_{lt}, B_{lt}$)

State vector: $x_{lt} = [p,\ r,\ \phi,\ \psi,\ v]^T$ | Control vector: $u_{lt} = [\delta_a,\ \delta_r]^T$.

| Computed (This Toolkit) | Reference (Magni et al. [2, p. 285]) |
| :---: | :---: |
| $A_{lt} = \begin{bmatrix} -1.2668 & 0.5499 & 0.0000 & 0.0000 & -0.0242 \cr 0.0522 & -0.5207 & 0.0000 & 0.0000 & 0.0045 \cr 1.0000 & 0.0282 & 0.0000 & 0.0000 & 0.0000 \cr 0.0000 & 1.0004 & 0.0000 & 0.0000 & 0.0000 \cr 2.2560 & -79.9682 & 9.8031 & 0.0000 & -0.1699 \end{bmatrix}$ | $A_{lt} = \begin{bmatrix} -1.2667 & 0.5498 & 0 & 0 & -0.0242 \cr 0.0522 & -0.5207 & 0 & 0 & 0.0045 \cr 1 & 0.0284 & 0 & 0 & 0 \cr 0 & 1.0004 & 0 & 0 & 0 \cr 2.2678 & -79.7679 & 9.7879 & 0 & -0.1699 \end{bmatrix}$ |
| $B_{lt} = \begin{bmatrix} -0.8403 & 0.2904 \cr -0.0176 & -0.3325 \cr 0.0000 & 0.0000 \cr 0.0000 & 0.0000 \cr 0.0000 & 2.0384 \end{bmatrix}$ | $B_{lt} = \begin{bmatrix} -0.8402 & 0.2904 \cr -0.0176 & -0.3325 \cr 0 & 0 \cr 0 & 0 \cr 0 & 2.0384 \end{bmatrix}$ |


$$
\begin{array}{|c|c|}
\hline
\textbf{Computed (This Toolkit)} & \textbf{Reference (Magni et al. [2, p. 286])} \\
\hline
A_{lg} = \begin{bmatrix}
-0.9825 & 0.0000 & -0.0007 & -0.0161 \\
1.0000 & 0.0000 & 0.0000 & 0.0000 \\
-2.1823 & -9.8031 & -0.0325 & 0.0737 \\
77.3574 & -0.2765 & -0.2263 & -0.6681
\end{bmatrix}
&
A_{lg} = \begin{bmatrix}
-0.9825 & 0 & -0.0006 & -0.0161 \\
1 & 0 & 0 & 0 \\
-2.1937 & -9.7758 & -0.0325 & 0.0743 \\
77.3570 & -0.7675 & -0.2264 & -0.6684
\end{bmatrix}
\\
\hline
B_{lg} = \begin{bmatrix}
-2.4379 & 0.2911 & 0.2911 \\
0.0000 & 0.0000 & 0.0000 \\
0.1828 & 9.8070 & 9.8070 \\
-6.4785 & 0.0000 & 0.0000
\end{bmatrix}
&
B_{lg} = \begin{bmatrix}
-2.4379 & 0.2912 \\
0 & 0 \\
0.1837 & 9.8100 \\
-6.4785 & 0
\end{bmatrix}
\\
\hline
\end{array}
$$


------------

### Longitudinal State-Space Comparison ($A_{lg}, B_{lg}$)

#### State Matrix ($A_{lg}$)

| **Computed** | $q$ | $\theta$ | $u$ | $w$ | **Reference [2]** | $q$ | $\theta$ | $u$ | $w$ |
| :--- | :---: | :---: | :---: | :---: | :--- | :---: | :---: | :---: | :---: |
| **$\dot{q}$** | -0.9825 | 0.0 | -0.0007 | -0.0161 | **$\dot{q}$** | -0.9825 | 0 | -0.0006 | -0.0161 |
| **$\dot{\theta}$** | 1.0000 | 0.0 | 0.0 | 0.0 | **$\dot{\theta}$** | 1 | 0 | 0 | 0 |
| **$\dot{u}$** | -2.1823 | -9.8031 | -0.0325 | 0.0737 | **$\dot{u}$** | -2.1937 | -9.7758 | -0.0325 | 0.0743 |
| **$\dot{w}$** | 77.3574 | -0.2765 | -0.2263 | -0.6681 | **$\dot{w}$** | 77.3570 | -0.7675 | -0.2264 | -0.6684 |

#### Control Input Matrix ($B_{lg}$)

| **Computed** | $\delta_e$ | $\delta_{th1}$ | $\delta_{th2}$ | **Reference [2]** | $\delta_e$ | $\delta_{TH}$ |
| :--- | :---: | :---: | :---: | :--- | :---: | :---: |
| **$\dot{q}$** | -2.4379 | 0.2911 | 0.2911 | **$\dot{q}$** | -2.4379 | 0.2912 |
| **$\dot{\theta}$** | 0.0 | 0.0 | 0.0 | **$\dot{\theta}$** | 0 | 0 |
| **$\dot{u}$** | 0.1828 | 9.8070 | 9.8070 | **$\dot{u}$** | 0.1837 | 9.8100 |
| **$\dot{w}$** | -6.4785 | 0.0 | 0.0 | **$\dot{w}$** | -6



----------


### Lateral-Directional State-Space Comparison ($A_{lt}, B_{lt}$)

State vector: $x_{lt} = [p,\ r,\ \phi,\ \psi,\ v]^T$ | Control vector: $u_{lt} = [\delta_a,\ \delta_r]^T$.

$$
\begin{array}{lcl}
\text{Computed (This Toolkit)} & \qquad & \text{Reference (Magni et al. [2, p. 285])} \\[8pt]
A_{lt} = \begin{bmatrix}
-1.2668 & 0.5499 & 0.0000 & 0.0000 & -0.0242 \\
0.0522 & -0.5207 & 0.0000 & 0.0000 & 0.0045 \\
1.0000 & 0.0282 & 0.0000 & 0.0000 & 0.0000 \\
0.0000 & 1.0004 & 0.0000 & 0.0000 & 0.0000 \\
2.2560 & -79.9682 & 9.8031 & 0.0000 & -0.1699
\end{bmatrix}
& &
A_{lt} = \begin{bmatrix}
-1.2667 & 0.5498 & 0 & 0 & -0.0242 \\
0.0522 & -0.5207 & 0 & 0 & 0.0045 \\
1 & 0.0284 & 0 & 0 & 0 \\
0 & 1.0004 & 0 & 0 & 0 \\
2.2678 & -79.7679 & 9.7879 & 0 & -0.1699
\end{bmatrix}
\\[36pt]
B_{lt} = \begin{bmatrix}
-0.8403 & 0.2904 \\
-0.0176 & -0.3325 \\
0.0000 & 0.0000 \\
0.0000 & 0.0000 \\
0.0000 & 2.0384
\end{bmatrix}
& &
B_{lt} = \begin{bmatrix}
-0.8402 & 0.2904 \\
-0.0176 & -0.3325 \\
0 & 0 \\
0 & 0 \\
0 & 2.0384
\end{bmatrix}
\end{array}
$$





---------------


## REFERENCES
[1] P.F. Lambrechts et al. Robust flight control design challenge problem formulation and manual: the research civil aircraft (RCAM). Technical Publication TP-088-3, Group for aeronautical research and technology in Europe GARTEUR-FM(AG08), 1995.

[2] J.-F. Magni, S. Bennani, and J. Terlouw, Robust Flight Control, A Design Challenge (GARTEUR). Berlin, Germany: Springer-Verlag, 1997, vol. 224, Lecture Notes in Control and Information Sciences.

[3] U.S. Department of Defense, "Flying Qualities of Piloted Aircraft", Military Handbook MIL-HDBK-1797A, Dec. 19, 1997.
