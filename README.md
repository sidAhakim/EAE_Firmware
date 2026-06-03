# EAE Cooling Control Challenge

This document presents my solution to the EAE firmware challenge at Epiroc. The challenge required building firmware for a cooling plant for an inverter and DC-DC converter. 

AI was used as a learning tool for unfamiliar topics and for formatting some parts of the document.

## Layout

```
EAE_Firmware/
├── src/
│   ├── CAN/
│   │   ├── can.c               # Simulated CAN communication (req. 1)
│   │   └── can.h
│   │
│   ├── PID/
│   │   ├── pid.c               # PID controller (req. 2)
│   │   └── pid.h
│   │
│   ├── STATE_MACHINE/
│   │   ├── cooling_control.c   # Section 7 state machine (req. 3)
│   │   └── cooling_control.h
│   │
│   └── main.c                  # CLI args + Fluid heat simulation (req. 4)
│
├── tests/                      # GoogleTest unit tests (req. 7)
│   └── test_all.cpp            # 1 GTest test case for PID 
│
├── images/                     # for README
├── CMakeLists.txt              # Build with static linking using CMAKE (req. 5 and 8)
├── run.py                      # Python build/launcher (req. 6)
└── .gitignore
```

## Running the code:

The code can be run by executing `eae_firmware.exe` inside the dist folder. I have used static linking with CMake, so the project should not have any runtime dependencies. The `run.py` script can be used to build via CMake, pass command-line setpoints and PID parameters, and launch the executable.

Example Usage:
    1. python3 run.py                                      # uses default values: kp, ki, kd set to 1, setpoint set to 35°C
    2. python3 run.py --setpoint 40 --kp 12 --kd 1 --ki 2  # any subset of parameters in any order

The python code also copies the executable from the build folder and places it in root_dir/dist so that it survives .gitignore igonoring the build. Feel free to run the executable from there. It is a forever loop loaded with dfault values to demonstrate the firmware. Ignition is provided at 2 seconds, turned off at 80 seconds, and restarted at 85 seconds. Low coolant fault is injected between 60 and 70 seconds. Find the results section of this README for an in-depth discussion about these events.

## Solution Overview

The control core is driven by the State Machine described in section 7 (EAE_Coding). Detailed operational states are documented within it's corresponding README.

Building upon the state engine, I integrate a dynamic physics-based simulation to model thermal loops here, alongside a communication layer over a simulated CAN bus, and a custom PID controller to control the Radiator fan.

## PID Controller

The PID controller is implemented in `pid.c` and `pid.h`. As I do not have the ideal values for $K_p$, $K_i$, and $K_d$ at the start, I have set them all to 1. The target setpoint of the plant is **35°C**. 

Please note that the PID controller is used to update the **fan duty cycle** while the system is in the `RUNNING` state. The pump continues to use the predefined linear interpolation between temperature and pump duty cycle, as we want the water flow to operate linearaly and predictably without needing to deal with accelerating or decelerating water. I perform a trapezoidal caclulation for the integral part (2nd value onwards).

The PID controller modifies the standard textbook implementation in the following ways:

* **Error Sign Inversion:** $$\text{error} = \text{measurement} - \text{setpoint}$$
    This matches cooling system conventions where a system running hotter than the setpoint generates a *positive* error, prompting an increase in cooling effort.
* **Derivative on Measurement:** Calculating the derivative term on the measurement eliminates "derivative kick".
* **Anti-Windup:** Prevents the integral error term from accumulating uncontrollably (clamping) when the outputs hit their minimum or maximum operating limits.

## reference:
1. https://github.com/pms67/PID/blob/master/PID.c 
2. https://www.cds.caltech.edu/~murray/courses/cds101/fa04/caltech/am04_ch8-3nov04.pdf 
3. https://ctms.engin.umich.edu/CTMS/index.php?example=Introduction&section=ControlPID 

## CAN BUS

In this design, I have followed the Zephyr RTOS CAN driver style, building a set of functions to mimic a hardware CAN driver. 

While sending and receiving are implemented as a blocking/polling process in this simulation, a real production CAN bus architecture would utilize **interrupt-driven signaling**. Data would be safely copied from an Interrupt Service Routine (ISR) into a thread-safe message queue or circular buffer, deferring heavier frame processing to a lower-priority thread context.

In this simulation, the **PUMP** control and the **Output Display** are simulated as nodes running over the CAN bus (per the supplied datasheets).

### Implemented Functionality
* **CAN Bus Simulation:** Configured as a shared circular ring buffer.
* **`can_send()` / `can_receive()`:** Pushes messages to the buffer head and reads from the tail.
* **Pseudo-J1939 Frame Format:** "Pseudo" because I use a simplified 16-bit ID, whereas standard SAE J1939 employs a 29-bit extended identifier containing Priority, PGN, and Source Address.
* **Node Abstraction & Filtering:** Nodes are defined as structs with a registration process and acceptance filters to white-list specific message IDs.

### Functionality referenced but not implemented:
* Can timing

## reference:
1. https://docs.zephyrproject.org/latest/hardware/peripherals/can/index.html


## Thermal plant

The simulator models the thermal path connecting a lumped liquid volume, heat-generating components, and a dissipation radiator. While this assignment requires a the load to be an Inverter and and a DC-DC converter (ideally placed in parallel), this breakdown focuses on a single-load configuration to establish the mathmetical basis.

In the design of liquid_cooled system, I am mostly focused on heat transfer by convection Which is the heat transfer from a heated surface due to energy being transferred by random molecular motion (diffusion) and by bulk macroscopic motion of fluid. Such motion, in the presence of a temperature gradient, contributes to heat transfer [1 - CH 1.2.2]. In our case we are dealing with forced convection, as the flow is caused by an external pump. The resulting equation is Newton's law of cooling:

$$
q'' = q_h(T_s - T)
$$

where:
- $q''$ = convective heat flux (W/m²)
- $q_h$ = heat transfer coefficient (W/m²·K)
- $T_s$ = surface temperature 
- $T$ = fluid temperature


Total heat transfer from load to coolant:
$$
Q = q_h A (T_s - T)
$$

where:
- $Q$ = Total heat transfer rate (W)
- $q_h$ = heat transfer coefficient (W/m²·K)
- $A$ = effective heat transfer area (m²)

$q_h$ depends on-
- pump speed
- coolant properties 
- geometry
- turbulence


The first law of thermodynamics [1 - Ch 1.3] states that the total energy of a system is conserved, so 

$$
\dot{E}_{\text{in}} - \dot{E}_{\text{out}} + \dot{E}_{\text{g}} = \dot{E}_{\text{st}}
$$

Where:

- $\dot{E}_{\text{in}}$ = Rate of energy entering the system (W)  
- $\dot{E}_{\text{out}}$ = Rate of energy leaving the system (W)  
- $\dot{E}_{\text{g}}$ = Rate of thermal energy generation inside the system (W)  
- $\dot{E}_{\text{st}}$ = Rate of energy storage/accumulation within the system (W)

To simplify our thermal system, a lumped capacitance model can be used. $\dot{E}_{\text{st}}$ [5.1] becomes 

$$
\dot{E}_{\text{st}} = \rho V C_p \frac{dT}{dt} = m C_p \frac{dT}{dt}
$$

Where:

- $\rho$ = Density of the material (kg/m³)  
- $V$ = Volume of the system (m³)  
- $m$ = Mass of the system (kg), where $m = \rho V$
- $C_p$ = Specific heat capacity at constant pressure (J/kg·K)  
- $T$ = Temperature (°C)  
- $\frac{dT}{dt}$ = Rate of change of temperature over time (°C/s)  

Now if we want to model the temparature rate if energy storage in the load (inverter and dc-dc),we could say at a high level:

$$
\text{Rate of energy accumulation at inverter}
=
\text{Rate of energy generated}
-
\text{Rate of cooling}
$$


$$
m_{\text{inv}} C_{p,\text{inv}} \frac{dT_s}{dt} = Q_{\text{generated}} - q_h A (T_s - T)
$$

Where:

- $m_{\text{inv}}$ = Mass of the inverter (kg)  
- $C_{p,\text{inv}}$ = Specific heat capacity of the inverter material (J/kg·K)  
- $T_s$ = Surface temperature of the inverter (°C)  
- $\frac{dT_s}{dt}$ = Rate of change of inverter surface temperature over time (°C/s)  
- $Q_{\text{generated}}$ = Inverter running converted into heat (W)  
- $q_h$ = Convective heat transfer coefficient (W/m²·K)  
- $A$ = Heat transfer surface area (m²)  
- $T$ = Coolant temperature  (°C)

To isolate Surface temperature of the inverter, we can do:

$$\frac{dT_s}{dt} = \left( \frac{Q_{\text{generated}}}{m_{\text{inv}} C_{p,\text{inv}}} \right) - \left( \frac{q_h A}{m_{\text{inv}} C_{p,\text{inv}}} \right) (T_s - T)$$



To solve a differential equation in software, we can use Euler's Method for finite difference discretization.

The derivative $\frac{dT}{dt}$ is approximated for a small time step $\Delta t$ as:$$\frac{dT}{dt} \approx \frac{T_{\text{new}} - T_{\text{old}}}{\Delta t}$$
$$T_{\text{new}} = T_{\text{old}} + \left( \frac{dT}{dt} \right) \Delta t$$

$$
T_{\text{new}} = T_{\text{old}} + \left( \frac{Q_{\text{generated}}}{m_{\text{inv}} C_{p,\text{inv}}} - \frac{q_h A}{m_{\text{inv}} C_{p,\text{inv}}}(T_{\text{old}} - T) \right)\Delta t
$$

Similarly for coolant to radiator, 

$$
T_{\text{coolant, new}} = T_{\text{coolant, old}} + \left( \frac{q_h A_{\text{inv}}}{m_{\text{cool}} C_{p,\text{fluid}}}(T_{\text{inv}} - T_{\text{coolant, old}}) - \frac{q_h A_{\text{rad}}}{m_{\text{cool}} C_{p,\text{fluid}}}(T_{\text{coolant, old}} - T_{\text{ambient}}) \right)\Delta t
$$

### Simplified Energy Balance Equations

$$
T_{\text{inv,new}} = T_{\text{inv,old}} + \left( Q_{\text{inv}} - Q_{\text{inv}\rightarrow\text{coolant}} \right)\Delta t
$$

$$
T_{\text{coolant,new}} = T_{\text{coolant,old}} + \left( Q_{\text{inv}\rightarrow\text{coolant}} - Q_{\text{coolant}\rightarrow\text{rad}} \right)\Delta t
$$


$$\text{Q\_inv} = \frac{Q_{\text{generated}}}{m_{\text{inv}} C_{p,\text{inv}}}$$

Let's say it's a $150\text{ kW}$ inverter operating at 95% efficiency. That means 5% is lost as heat:$$Q_{\text{generated}} = 150,000\text{ W} \times 0.05 = 7500\text{ W}$$

Let's say the aluminum cold plate and power modules weigh about $2\text{ kg}$ ($m_{\text{inv}}$). Aluminum has a specific heat ($C_{p,\text{inv}}$) of $900\text{ J/kg}\cdot\text{K}$

So, $$\text{Q\_inv} = \frac{7500\text{ Joules/second}}{2\text{ kg} \times 900\text{ Joules/kg}\cdot\text{K}} = \frac{7500}{1800} \approx \mathbf{4.17\text{ }^\circ\text{C/s}}$$

Now to get $Q_{\text{inv}\rightarrow\text{coolant}}$ we can use the table from the book [1 - table 1.1]. a typical forced convection heat transfer coefficient ($q_h$) ranges from $100\text{ W/m}^2\cdot\text{K}$ (at low flow) to $20,000\text{ W/m}^2\cdot\text{K}$. Lets assume we are somewhere in the middle, so at minimum pump speed, we are at $1000\text{ W/m}^2\cdot\text{K}$ and at maximum pump speed we are at $4600\text{ W/m}^2\cdot\text{K}$. And let's assume surface area $A_{\text{inv}}$ is $0.04\text{ m}^2$ 

At minimum flow:

$$
q_h A = 1000 \times 0.04 = 40\ \text{W/K}
$$
$$
\frac{40\ \text{W/K}}{1800\ \text{J/K}}
\approx 0.022\ \text{s}^{-1}
$$

At maximum flow:

$$
q_h A = 4600 \times 0.04 = 184\ \text{W/K}
$$



Maximum added range:

$$
\frac{184 - 40}{1800}
=
\frac{144}{1800}
\approx 0.08\ \text{s}^{-1}
$$

Now to get $Q_{\text{coolant}\rightarrow\text{ambient}}$ we can use the charts shown in [2]. Lets assume $50\text{ W/m}^2\cdot\text{K}$ at low fan speed and with fan at high speed [3] $168\text{ W/m}^2\cdot\text{K}$. If area is $1.5\text{ m}^2$

Without fan working:
$$
q_h A_r = 50 \times 1.5 = 75\ \text{W/K}
$$
At high fan speed:
$$
q_h A_r = 168 \times 1.5 = 252\ \text{W/K}
$$

A standard 50/50 mixture of automotive antifreeze (ethylene glycol) and water has a specific heat capacity of approximately $3500\text{ J/kg}\cdot\text{K}$. if we have about $2kg$ of fluid,

Minimum/Baseline Cooling Rate (Fan Off / Natural Airflow):$$\text{q\_h\_rad}_{\text{min}} = \frac{75\text{ W/K}}{7000\text{ J/K}} \approx \mathbf{0.0107\text{ s}^{-1}}$$

Maximum Cooling Rate (Fan at 100%):$$\mathtt{q\_h\_rad}_{\text{max}} = \frac{252\text{ W/K}}{7000\text{ J/K}} \approx \mathbf{0.036\text{ s}^{-1}}$$ The difference between max and min performance is $0.036 - 0.0107 = \mathbf{0.0253\text{ s}^{-1}}$

These values are used in the step() function in main.c


## Reference:
1. F. Incropera and D. DeWitt, “Fundamentals of Heat and Mass Transfer,” 6th Edition, J. Wiley & Sons, New York, 2007
2. https://www.engineeringtoolbox.com/overall-heat-transfer-coefficient-d_434.html#:~:text=Air%20%2D%2010%20to%20100%20W,000%20W%2Fm2K
3. https://www.researchgate.net/publication/397980466_Thermal_Performance_Analysis_of_a_Cross-Flow_Automotive_Radiator_under_Variable_Air_and_Coolant_Flow



## Results

To perform the following tests, I have set up a case where the system is turned on from off at 2 seconds, after 2 seconds of INIT, the system automatically transitions to RUNNING. Ignition will stay on until 100s, turn off for 20 seconds, and then stay on from 120 seconds onwards. To simulate an error, I introduce low coolant level between 50 and 60 seconds.  

For the temperature, I have used the same convention from the previous challenge. I start WARNING when we reach **70°C**, at **75°C** I additionally ask the load to Derate, and at **80°C** we are in CRITICAL situation, I ask the load to shutdown to protect the system.

As the fan is the only one being run with PID, it turns on when error is positive (after hitting the setpoint of **35°C**)

The headers for the each of the columns are shown here:

![Output column headers](images/Column_header.png)

Running the system with the aforementioned values results in the following output. 

![Initial plant run](images/plant_run_01_initial.png)

As we can see, we have a problem. The thermal plant is just unable to keep up with the heat generated. We saturate heavily throughout the runtime. 

Going back to the values of the previous section, I test with the following changes:

## 1. Use a smaller and more efficient inverter:

Let's go with a modest $100\text{ kW}$ inverter operating at 97% efficiency. That brings previous calculation down to- 

$$\text{Q\_inv} \approx \mathbf{1.67\text{ }^\circ\text{C/s}}$$

We can also use another material than aluminum that has higher specific heat capacity to lower this value even further.

changing this in the system results in the following output:

![Plant run after reducing heat load](images/plant_run_02_reduced_load.png)

As we can see from the ouput, the situation got better, temparature values are rising slower. And did not need to derate or request load shutdown. However, we are still touching our limits, let's try to increase our cooling power next. 

## 2. Add more cooling power:

For $Q_{\text{inv}\rightarrow\text{coolant}}$, we took heat transfer coefficient ($q_h$) ranging from $1000\text{ W/m}^2\cdot\text{K}$ at minimum pump speed and at maximum pump speed we were at $4600\text{ W/m}^2\cdot\text{K}$. Lets increase our coefficient at max_speed to be $8000\text{ W/m}^2\cdot\text{K}$. We are still within the range of the textbook specified values

At minimum flow:

$$
q_h A = 1000 \times 0.04 = 40\ \text{W/K}
$$
$$
\frac{40\ \text{W/K}}{1800\ \text{J/K}}
\approx 0.022\ \text{s}^{-1}
$$

At maximum flow:

$$
q_h A = 8000 \times 0.04 = 320\ \text{W/K}
$$



Maximum added range:

$$
\frac{320 - 40}{1800}
=
\frac{280}{1800}
\approx 0.156\ \text{s}^{-1}
$$


Plugging these back into the code: - 

![Plant run after upgrading pump only](images/plant_run_03_pump_only.png)

 did not actually help the situation. Increasing the coefficient means heat dumps out of the inverter and into the coolant at a much faster rate. However as it is a closed loop system, the radiator now has become a bottle neck and can't get rid of the heat fast enough. Let's simultaneously make the readiator better at dissipating heat.


For $Q_{\text{coolant}\rightarrow\text{ambient}}$ we assumed $50\text{ W/m}^2\cdot\text{K}$ at low fan speed / off and $168\text{ W/m}^2\cdot\text{K}$ with fan at high speed. Let's assume that we have found a much better radiator fan-combo that provides $350\text{ W/m}^2\cdot\text{K}$ at max fan speed

Without fan working:
$$
q_h A_r = 50 \times 1.5 = 75\ \text{W/K}
$$
At high fan speed:
$$
q_h A_r = 350 \times 1.5 = 525\ \text{W/K}
$$

Instead of the standard 50/50 mixture of automotive antifreeze, we can also look for a better coolant. But sticking to the original coolant for now. 

Minimum/Baseline Cooling Rate (Fan Off / Natural Airflow):$$\text{q\_h\_rad}_{\text{min}} = \frac{75\text{ W/K}}{7000\text{ J/K}} \approx \mathbf{0.0107\text{ s}^{-1}}$$

Maximum Cooling Rate (Fan at 100%):$$\mathtt{q\_h\_rad}_{\text{max}} = \frac{525\text{ W/K}}{7000\text{ J/K}} \approx \mathbf{0.075\text{ s}^{-1}}$$ The difference between max and min performance is $0.075 - 0.0107 = \mathbf{0.0643\text{ s}^{-1}}$

Upon testing the system for a longer time by removing any fault injection, we can see that the system can hold a steady temperature (although pump and fan are very maxed out). 

![Balanced plant run](images/plant_run_04_balanced.png)

The loop successfully balances. The system settles into an equilibrium that holds a steady operating temperature, proving the firmware can regulate the plant.


## Fault demonstration

Here I simulate a low coolant fault. As the errors are latched intentionally. A low-coolant fault means a physical condition was breached. So even when the level reading comes back to normal, recovery requires an ignition cycle, which is designed to be a deliberate operator action and an opportunity to investigate.

Low coolant fault is injected at 20 seconds, and removed at 25 seconds. Errors are latched, and only cleared after a restart at 30 seconds. As soon as error happens, we can see pump goes into a safe lowest RPM operation for safety, and fan blasts at 100% to dissipate heat as fast as possible. And load is requested to shutdown as a safety measure.

![Fault injection](images/plant_run_05_fault_injection.png)

## GTEST

GTEST works with C++ only, and provides an excellent set of tools to perfom unit testing. I have not had the opportunity to implement GTEST before. And if I knew about how it worked earlier, I would have used GTESTS while develioping each units of the code. Here I have demonstrated the use of GTEST to show steady state behaviour. It tests if the PID controller outputs 0.0 when the system error is 0, hence mathmetical calculation should be 0. We can include many more tests.

I would also like to use GTEST to tune the PID parameters kp, kd, ki.

## Conclusion

The control firmware is structurally complete and fully capable of maintaining loop stability when matched with properly balanced plant parameters. The PID baseline parameters can be adjusted to make the fan ramp up and down smoother. To do this, I could focus on using standard Zeigler-Nichols method. A GTEST setup to tune these parameters and edge case handling on each of the modules can be implemented to further make the system better. 
