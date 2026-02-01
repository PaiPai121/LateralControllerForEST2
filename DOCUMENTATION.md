# Lateral Controller Plugin Documentation

## Overview
The Lateral Controller is a plugin for Euro Truck Simulator 2 Lane Assist (ETS2LA) that provides lane keeping assistance through advanced control algorithms. It enables automatic steering control to keep the truck in its lane by calculating appropriate steering corrections based on the vehicle's position relative to the planned route.

## Directory Structure
```
LateralController/
├── __init__.py           # Plugin initialization and registration
├── main.py              # Main plugin logic and control loop
├── logic.py             # Control algorithms (PID, Double Loop, MPC)
├── controls.py          # Control event definitions
├── ui.py                # Settings UI page
├── settings.py          # Configuration settings
└── core/                # Core controller base classes
    ├── controller_base.py  # Abstract base class for controllers
    └── pid_controller.py   # PID controller implementation
```

## Components

### 1. Main Plugin (`main.py`)
The main plugin class implements the `ETS2LAPlugin` interface and manages:
- Plugin lifecycle (init, run methods)
- Vehicle state acquisition from TruckSimAPI
- Path data processing from Route module
- Control algorithm execution
- Steering output to the game
- Visualization and debugging information

### 2. Control Algorithms (`logic.py`)
Three different control strategies are implemented:

#### SimplePIDController
- Single-loop PID controller with adaptive gains
- Adjusts gains based on vehicle speed for stability
- Includes integral anti-windup and derivative filtering
- Features feed-forward compensation based on road curvature

#### DoubleLoopPIDController
- Dual-loop control architecture (position outer loop, heading inner loop)
- More sophisticated control with separate position and heading regulation
- Includes coordinate system alignment and gradient smoothing
- Better handling of complex maneuvers

##### Working Principle
The DoubleLoopPIDController implements a cascaded control structure with two control loops working in coordination:

**Outer Loop (Position Loop)**:
- Input: Lateral position error (ey)
- Controller: PI controller (proportional-integral)
- Output: Desired heading angle correction

The outer loop adjusts the desired heading based on how far the vehicle is from the path. When the vehicle is far from the path, it generates a larger heading correction to guide the vehicle back toward the path.

**Inner Loop (Heading Loop)**:
- Input: Difference between actual heading and desired heading
- Controller: PD controller (proportional-derivative)
- Output: Steering control command

The inner loop precisely controls the actual heading of the vehicle to quickly reach the desired heading calculated by the outer loop.

**Process Flow**:
1. Calculate lateral position error (ey) and heading error (ep)
2. Outer loop processes position error using PI controller to output desired heading correction
3. Inner loop calculates difference between desired and actual heading
4. Inner loop uses PD controller to generate steering command
5. Apply rate limiting to prevent abrupt steering changes

#### MPCController (Model Predictive Control)
- Advanced predictive control algorithm
- Uses vehicle dynamics model to predict future states
- Optimizes steering inputs over a prediction horizon
- Includes constraints and cost functions for smooth control

##### Working Principle
Model Predictive Control (MPC) is an advanced control strategy that uses the system's dynamic model to predict system behavior over a period of time and determines the optimal control input sequence by solving an optimization problem.

**Core Concept**:
At each control cycle, MPC solves a finite-horizon optimization problem:
1. Based on current system state and prediction model, predict system behavior for N time steps
2. Minimize a cost function to determine the optimal control sequence
3. Only implement the first control input, then repeat the process at the next time step

**Vehicle Kinematics Model**:
The MPC controller uses a simplified bicycle model to describe vehicle motion:
```
ėy = v × sin(ep)
ėp = -v × tan(δ) / L + κ × v
```
Where:
- `ey`: Lateral position error
- `ep`: Heading error
- `v`: Vehicle longitudinal velocity
- `δ`: Steering angle
- `L`: Wheelbase
- `κ`: Path curvature

**Prediction Equations**:
For prediction horizon N, MPC predicts future states:
```
ey(k+i+1) = ey(k+i) + v × sin(ep(k+i)) × dt
ep(k+i+1) = ep(k+i) + (-v × tan(δ(k+i)) / L + κ × v) × dt
```

**Optimization Problem**:
MPC solves the following optimization problem:
```
min Σ(i=0 to N-1) [Q × ey²(k+i+1) + Q × ep²(k+i+1)] +
    Σ(i=0 to N-1) [R × δ²(k+i) + W × (δ(k+i) - δ(k+i-1))²]
```
Where:
- `Q`: State error weight matrix
- `R`: Control input weight matrix
- `W`: Control rate weight matrix

**Key Technologies**:
1. Weight Design: Balances attention to position error, heading error, control effort, and control rate
2. Delay Compensation: Accounts for inherent system delays in the prediction model
3. Constraint Handling: Limits steering angle range and rate of change

**Advantages**:
1. Predictive: Can anticipate future states and make proactive control decisions
2. Multi-objective Optimization: Considers multiple control objectives and constraints simultaneously
3. Constraint Handling: Naturally handles control input and state constraints
4. Robustness: Has certain robustness to model uncertainty and external disturbances

### 3. Settings (`settings.py`)
Configuration options for the plugin:
- Enable/disable the lateral controller
- Activation key binding
- Maximum steering angle limits
- Steering sensitivity adjustment
- Response time tuning
- Debug information display

### 4. User Interface (`ui.py`)
Provides a settings page in the ETS2LA interface with controls for:
- Enabling/disabling the controller
- Setting activation key
- Adjusting steering parameters
- Toggling debug information

### 5. Controls (`controls.py`)
Defines the control event for toggling the lateral controller on/off, default bound to the 'P' key.

### 6. Core Framework (`core/`)
Contains base classes and reusable components:
- `LateralControllerBase`: Abstract interface for all controllers
- `CascadedPIDController`: Alternative PID implementation

## How It Works

### Initialization
1. The plugin registers itself with ETS2LA
2. Initializes references to required modules (TruckSimAPI, SDKController, ShowImage)
3. Sets up the selected control algorithm
4. Configures initial state variables

### Main Control Loop
1. **Update Inputs**: Acquires vehicle state (position, speed, heading) from TruckSimAPI
2. **Environment Sensing**: Calculates lateral error and path curvature
3. **Safety Checks**: Validates path availability and error bounds
4. **Control Calculation**: Executes the selected control algorithm
5. **Output Application**: Applies calculated steering to the game

### Control Algorithm Selection
The plugin supports three controller types:
- `SimplePID`: Basic PID control for straightforward scenarios
- `DoubleLoopPID`: Enhanced dual-loop control for better performance
- `MPC`: Advanced predictive control for optimal handling

## Features

### Adaptive Control
- Speed-dependent gain scheduling for improved stability at different speeds
- Automatic parameter adjustment based on driving conditions

### Safety Mechanisms
- Lateral error threshold protection (disengages if error exceeds 2.0m)
- Smooth transition between manual and automated control
- Fallback to manual control in case of system failures

### Visualization
- Real-time status display showing controller state
- Graphical representation of vehicle position relative to path
- Debug information overlay with performance metrics

### Multiple Control Strategies
- Choice of three different control algorithms
- Easy to extend with additional control methods
- Consistent interface across all controller types

## Configuration

The plugin can be customized through the settings UI:
- Activation key (default: 'P')
- Maximum steering angle limit
- Sensitivity multiplier
- Response time constant
- Debug information display

## Dependencies

The plugin relies on several ETS2LA modules:
- `TruckSimAPI`: For vehicle state information
- `SDKController`: For steering input/output
- `Route`: For path planning data
- `ShowImage`: For visualization overlays