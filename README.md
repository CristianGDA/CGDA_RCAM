# NONLINEAR 6-DOF TRIM, LINEARIZATION AND FLYING QUALITIES ASSESSMENT FOR THE GARTEUR RCAM

Flight dynamics toolkit for the twin engine Research Civil Aircraft Model (RCAM), which was developed by the Group for Aeronautical Research and Technology in Europe (GARTEUR[1, 2]).

> [!TIP]
> **RCAM background:** The derivation of the 6-DoF equations of motion with the reference frames, and RCAM physical, geometric and aerodynamic parameters is detailed in [Chapter 2](thesis_extract/chapter_2_rcam_model.pdf) (in Spanish) of my thesis. The trim computation and numerical linearization algorithms (originally developed in MATLAB/Simulink) are documented in [Chapter 3](thesis_extract/chapter_3_trim_linearization.pdf) (in Spanish).

> [!TIP]
> If a PDF fails to load or appears blank in GitHub's web viewer, please download the file to open it locally.

---------------

## TABLE OF CONTENTS

- [Overview](#overview)
- [Results](#results)
  - [Terminal Inputs](#terminal-inputs)
  - [Terminal Output](#terminal-output)
- [Code Validation](#code-validation)
  - [Required Flight Condition and Code Setup](#required-flight-condition-and-code-setup)
  - [Longitudinal State Space Comparison](#longitudinal-state-space-comparison-a_lg-b_lg)
  - [Lateral-Directional State Space Comparison](#lateral-directional-state-space-comparison-a_lt-b_lt)
- [Toolkit Installation and Usage](#toolkit-installation-and-usage)
- [Project Structure](#project-structure)
- [Future Work](#future-work)
- [License](#license)
- [Contact](#contact)
- [References](#references)


-----------

## OVERVIEW
This toolkit models, simulates and evaluates the nonlinear and linearized 6-DoF flight dynamics of the GARTEUR RCAM around a steady, straight and level trim condition through the following implementations:

1. **Nonlinear 6-DoF RCAM dynamics:** Implements the GARTEUR RCAM equations of motion and navigation including mass, inertia, and geometric parameters, aerodynamic forces and moments, and twin engine propulsion.
2. **Actuator and engine dynamics:** Models actuator and engine throttle dynamics using first-order systems with position and rate saturations for all control inputs ($\delta_a$, $\delta_e$, $\delta_r$, $\delta_{th1}$, $\delta_{th2}$).
3. **Trim solver:** Computes the steady state, straight and level flight condition via constrained numerical optimization (SLSQP).
4. **Numerical linearization:** Extracts decoupled longitudinal and lateral-directional state space matrices ($A$, $B$) via central finite differences.
5. **Flying qualities assessment:** Evaluates flight modes against **MIL-HDBK-1797A (Class III, Category B)** Level 1 criteria[3].
6. **Nonlinear time domain response:** Compares ideal (instantaneous) control inputs against modeled actuator and engine throttle dynamics including rate and position limits, under doublet inputs.

> [!IMPORTANT]
> **Modeling Assumptions & Limitations:**
> - The equations of motion and navigation assume a flat, non-rotating Earth with constant air density and gravity (no altitude effects). Therefore, trim computation only requires the desired airspeed and a reference altitude as inputs.
> - The flat, non-rotating Earth and constant atmosphere assumptions limit the model to local flight analysis and is not design for long range trajectories or large altitude variations.
## RESULTS

> ### Terminal Inputs
Running `RCAM_main.py`, the terminal will require two inputs to define the steady state, straight and level flight condition.

**Desired trim airspeed ($V_a$):** Because the RCAM aerodynamic model is defined for the approach envelope, valid trim airspeed range comes from `60 m/s` to `140 m/s` (near upper engine thrust saturation). 

**Initial altitude ($h$):** Sets as initial altitude reference for time domain responses. From GARTEUR RCAM specification[1, 2], air density is assumed constant at standard sea level conditions ($\rho = 1.225\text{ kg/m}^3$) regardless of altitude.

> [!TIP]
> **Aircraft configuration:** Mass, inertia tensor, center of gravity position, geometric properties and others can be modified in `rcam_parameters.py` or reassigned on the parameter dataclass instance in `RCAM_main.py`. The complete parameter tables, ranges and limits of the RCAM are presented in [Chapter 2](thesis_extract/chapter_2_rcam_model.pdf) of my thesis.

The following nominal flight condition inputs are used for the results: 

(default CG position $X_{cg} = 0.23\bar{c}$, $Y_{cg} = 0.0\bar{c}$, $Z_{cg} = 0.10\bar{c}$):

- **Desired trim velocity ($V_a$):** `85 m/s` 

- **Initial altitude ($h$):** `1000 m`

---------------
>### Terminal Output

After entering the inputs, the terminal displays the following results:

#### 1. **Simulation Header and Summary**

Displays the aircraft information, flight condition, and the **MIL-HDBK-1797A** reference standard used for flying qualities evaluation.

<p align="center">
  <img src="img/summary.png" width="500" alt="Summary description">
</p>


#### 2. **Trim Condition Results** 

Two summary tables are displayed: the steady state trim vector ($x_0$) and the input vector ($u_e$) required to maintain trim condition. These vectors are computed via SLSQP, converging in this example to a residual of $8.9467 \times 10^{-10}$

At the desired trim airspeed of $V_a = 85\text{m/s}$, straight and level flight is maintained with $\theta = \alpha = 0.3364^\circ$. To achieve this flight condition, the  elevator requires a deflection of $\delta_e = -5.9689^\circ$, and symmetric throttle settings of $\delta_{th1} = \delta_{th2} = 4.5651^\circ$ which is within actuator limits. More details consult [chapter 2](thesis_extract/chapter_2_rcam_model.pdf).

> [!NOTE]
> These trim vectors ( $x_0$,  $u_e$) are used to initialize the nonlinear time domain simulation in steady state, straight and level flight condition. They are also used to linearize around the trim condition and for control system design.

<p align="center">
  <img src="img/trim_tables.png" width="500">
</p>

#### 3. **Decoupled Linearized State Space Matrices ($A, B$)** 

Displays the linearized $9 \times 9$ state matrix (reordered into decoupled longitudinal $4 \times 4$ and lateral-directional $5 \times 5$ submatrices) and ($9 \times 5$) control matrix via central finite differences. These matrices enable modal stability analysis and linear flight control system design.

<p align="center">
  <img src="img/matrices.png" width="500">
</p>



#### 4. **Dynamic Stability and Flying Qualities Assessment**
   
Summarizes the modal parameters for longitudinal and lateral-directional flight modes and evaluates Level 1 compliance against **MIL-HDBK-1797A** for Class III (Large, heavy, low to medium maneuverability aircraft transport), Category B (Cruise)[3].

> [!NOTE]
> **FLYING QUALITIES LEVELS:** From MIL-HDBK-1797A, flying qualities are graded by pilot workload and mission effectiveness rather than strict stability.
> - **Level 1 (Satisfactory):** Flying qualities clearly adequate for the mission flight phase. Desired performance is achievable with no more than minimal pilot compensation.
> - **Level 2 (Acceptable):** Flying qualities adequate to accomplish the mission Flight Phase, but with some increase in pilot workload or degradation in mission effectiveness, or both.
> - **Level 3 (Controllable):** The aircraft can still be controlled safely, though pilot workload is excessive or mission effectiveness is inadequate, or both.

<p align="center">
  <img src="img/stability.png" width="500">
</p>

At this trim condition, all modes satisfy the evaluated Level 1 criteria, which confirms the dynamic stability for Category B flight phases without requiring stability augmentation.


#### 5. Nonlinear Doublet Response 
A selection menu allows plotting the nonlinear time domain responses to doublet input on each control surface or symmetric engine throttle. 

> [!TIP]
> Perturbation parameters such as amplitude, pulse width, and start time of the doublet input can be configured in `doublet_response.py`): 

<p align="center">
  <img src="img/plot_menu.png" width="500">
</p>

##### - Longitudinal Example: Engine Throttle Doublet

The following plot shows the response to a symmetric **$\pm 3^\circ$ engine throttle doublet** applied around the trim engine throttle value ($\delta_{th1,2} = 4.5651^\circ \pm 3^\circ$), starting at $t = 10\text{ s}$ with a $5\text{ s}$ pulse duration per half cycle ($10\text{–}15\text{ s}$ positive pulse, $15\text{–}20\text{ s}$ negative pulse):

<p align="center">
  <img src="img/engine_doublet.png" width="600">
</p>

Three subplots are displayed:

- **Top subplot (Control Input):** Compares the ideal doublet command (dashed) against the modeled engine throttle doublet response (solid) implemented as a first-order model (time constant, saturation and rate limits are defined in dataclass `rcam_parameters.py` )
- **Middle subplot (Attitude and Incidence):** Compares angle of attack ($\alpha$) and pitch attitude angle ($\theta$) for the ideal vs modeled engine doublet response. This plot illustrates short period transient followed by the phugoid oscillation.
- **Bottom subplot (Airspeed and Altitude):** Shows the phugoid energy exchange (kinetic and potential) between airspeed ($V$) and altitude ($h$) 

##### - Lateral-Directional Example: Rudder Doublet
Applying a $\pm 3^\circ$ **rudder doublet** excites the coupled yaw–roll dynamics, showing the **Dutch roll** oscillation and the spiral mode:
<p align="center">
  <img src="img/rudder_doublet.png" width="600">
</p>

--------------
## CODE VALIDATION

To validate the nonlinear 6-DoF model, trim solver, and numerical linearization, the decoupled state space matrices are compared against the linear model published in the RCAM reference documentation [2, chapter 20] [(pp. 285–287)](references/validation_models.pdf).

### Required Flight Condition and Code Setup
The reference flight condition is defined by the following aircraft configuration:

| Parameter | Value |
| :--- | :--- |
| mass ($m$) | $120{,}000\text{ kg}$ |
| Position of the Center of gravity in $\mathcal{F}_b$ | $X_{cg} = 0.23\bar{c}, \ Y_{cg} = 0, \ Z_{cg} = 0$ |

And the following desired trim inputs:

| Input | Value |
| :--- | :--- |
| Trim velocity ($V_a$) | $80 \text{ m/s}$ |
| Initial altitude ($h$) | $1000 \text{ m}$ |

To obtain the computed state space matrices, it is either possible to manually rewrite the aircraft default parameters (CoG, mass, etc.) inside the `rcam_parameters.py` dataclass or update instance attributes in `RCAM_main.py` using dot notation, then enter the trim airspeed and altitude when it is requested in the terminal window:

Using dot notation approach, it is required to uncomment the following lines of code in `RCAM_main.py` after instantiation to update the instance attributes.

```python
    # -----------------------------------------------------------------------------------------------------------------------------
    # Uncomment to validate the linear model against RCAM linear model from RCAM reference documentation [2], Chapter.20 (pp. 285-286)
    # Position of the Center of Gravity (stablished by documentation)
    param_profile1.Xcg = 0.23*param_profile1.cbar
    param_profile1.Ycg = 0.0
    param_profile1.Zcg = 0.0
    # -----------------------------------------------------------------------------------------------------------------------------
```

Next, uncomment the validation call located after the flying qualities tables section to display the decoupled matrices.

```python
    # ------------------- Model validation ----------------
    # Print decoupled matrices reordered to the RCAM reference documentation [2], Chapter.20 (pp. 285-286)
    validation_hdbk(A,B)
    # -----------------------------------------------------
```

Running `RCAM_main.py` produces the decoupled state space matrices, which are compared against RCAM Reference Documentation [2]:

### Longitudinal State Space Comparison ($A_{lg}, B_{lg}$)

State vector: $x_{lg} = [q,\ \theta,\ u,\ w]^T$ and Control vector: $u_{lg} = [\delta_e,\ \delta_{th1},\ \delta_{th2}]^T$

 (In the reference documentation, control matrix combines symmetric throttle into a single column $\delta_{TH}$).

$$
\begin{array}{|c|c|}
\hline
\textbf{Computed using this toolkit} & \textbf{RCAM Reference Documentation[2]} \\
\hline
A_{lg} = \begin{bmatrix}
-0.9825 & 0 & -0.0007 & -0.0161 \\
1 & 0 & 0 & 0 \\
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
0 & 0 & 0 \\
0.1828 & 9.8070 & 9.8070 \\
-6.4785 & 0 & 0
\end{bmatrix}
&
B_{lg} = \begin{bmatrix}
-2.4379 & 0.2912\\
0 & 0\\
0.1837 & 9.8100\\
-6.4785 & 0
\end{bmatrix}
\\
\hline
\end{array}
$$

### Lateral-Directional State Space Comparison ($A_{lt}, B_{lt}$)

State vector: $x_{lt} = [p,\ r,\ \phi,\ \psi,\ v]^T$ and the Control vector: $u_{lt} = [\delta_a,\ \delta_r]^T$

$$
\begin{array}{|c|c|}
\hline
\textbf{Computed using this toolkit} & \textbf{RCAM Reference Documentation[2]} \\
\hline
A_{lt} = \begin{bmatrix}
-1.2668 & 0.5499 & 0 & 0 & -0.0242 \\
0.0522 & -0.5207 & 0 & 0 & 0.0045 \\
1 & 0.0282 & 0 & 0 & 0 \\
0 & 1.0004 & 0 & 0 & 0 \\
2.2560 & -79.9682 & 9.8031 & 0 & -0.1699
\end{bmatrix}
&
A_{lt} = \begin{bmatrix}
-1.2667 & 0.5498 & 0 & 0 & -0.0242 \\
0.0522 & -0.5207 & 0 & 0 & 0.0045 \\
1 & 0.0284 & 0 & 0 & 0 \\
0 & 1.0004 & 0 & 0 & 0 \\
2.2678 & -79.7679 & 9.7879 & 0 & -0.1699
\end{bmatrix}
\\
\hline
B_{lt} = \begin{bmatrix}
-0.8403 & 0.2904 \\
-0.0176 & -0.3325 \\
0 & 0 \\
0 & 0 \\
0 & 2.0384
\end{bmatrix}
&
B_{lt} = \begin{bmatrix}
-0.8402 & 0.2904 \\
-0.0176 & -0.3325 \\
0 & 0 \\
0 & 0 \\
0 & 2.0384
\end{bmatrix}
\\
\hline
\end{array}
$$

Notice that the computed longitudinal and lateral-directional state space matrices are very close to the RCAM reference documentation[2], it confirms the numerical accuracy of this toolkit. 

## TOOLKIT INSTALLATION AND USAGE

Software requirements: 
* Python version 3.13 

**Steps:**
1. Clone the repository and enter to the project directory.

```bash
git clone https://github.com/CristianGDA/CGDA_RCAM.git
cd CGDA_RCAM
```

2. Install the required libraries from your terminal
   
```bash
   pip install -r requirements.txt
```

3. Run the toolkit executing the main script called: `RCAM_main.py`
   
4. When input is requested, enter the desired trim airspeed ($V_a$) and altitude ($h$) to compute the trim condition, linear state space matrices, and flying qualities tables.
   

## PROJECT STRUCTURE
```text
CGDA_RCAM/
├── img/                      # Figures, plots and tables for documentation
├── references/               # RCAM reference documentation and supporting literature
├── thesis_extract/           # Mathematical derivation (equations of motion, RCAM dynamics, trim and linearization) extracted from Cristian's thesis
├── RCAM_main.py              # Main Flight Dynamics Toolkit entry (trim, linearization, flying qualities and doublet input response plot)
├── rcam_parameters.py        # Aircraft physics and inertia, aerodynamic, propulsion and actuator dynamics parameters (dataclass)
├── aircraft_model.py         # Nonlinear 6DoF RCAM equations of motion and navigation (class)
├── trim_straight_level.py    # Straight and level flight trim computation
├── linearization.py          # Numerical linearization and state space decoupling
├── stability_qualities.py    # Modal analysis and flying qualities evaluation against MIL-HDBK-1797A
├── doublet_response.py       # Control surface and engine throttle doublet input and time domain response simulation
├── validation.py             # Matrix reordering against RCAM reference documentation
├── requirements.txt          # Required Python libraries
└── README.md                 # Project documentation
```

## FUTURE WORK
This toolkit will be expanded toward flight control system design and real time simulation to generate engineering data as well as to test, validate and compare control system architectures. The following extensions are proposed:

* **Flight Control System Design:** Implement, simulate, and compare different control architectures such as autopilots, Stability Augmentation Systems (SAS) and Control Augmentation Systems (CAS) validating them on the nonlinear 6-DoF model.
* **Fault and Parametric Uncertainty:** Create simulations where asymmetric thrust, stuck control surfaces and parametric uncertainties are introduced to evaluate controller robustness.
* **Coordinated Turn Trim:** Extend the trim solver beyond straight and level flight.
* **Joystick Integration:** Integrate a Thrustmaster joystick for real time manual flight simulation allowing the user to engage and disengage autopilot, SAS and CAS modes.

## LICENSE
This project is licensed under the **MIT License**. Please feel free to use, modify, and share this flight dynamics RCAM toolkit.

## CONTACT
If you have any questions or find any bugs, please feel free to contact me at: cgomezdaza@hotmail.com


## REFERENCES
[1] P.F. Lambrechts et al. Robust flight control design challenge problem formulation and manual: the research civil aircraft (RCAM). Technical Publication TP-088-3, Group for aeronautical research and technology in Europe GARTEUR-FM(AG08), 1995.

[2] J.-F. Magni, S. Bennani, and J. Terlouw, Robust Flight Control, A Design Challenge (GARTEUR). Berlin, Germany: Springer-Verlag, 1997, vol. 224, Lecture Notes in Control and Information Sciences.

[3] U.S. Department of Defense, "Flying Qualities of Piloted Aircraft", Military Handbook MIL-HDBK-1797A, Dec. 19, 1997.
