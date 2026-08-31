# 6-DOF Robotic Arm: Design, Simulation and Advanced Control

## 📋 Project Overview

This project presents the complete design, modeling, and simulation of a **6-degree-of-freedom (6-DOF) robotic manipulator** using MATLAB, Simulink, and Simscape. The project covers comprehensive kinematic and dynamic analysis, implementation of adaptive controllers, and comparison of path planning optimization algorithms.

**Authors:**
- Kianoush abbasloo
- amirmahdi Alikhani

  
**Date:** Spring 2025

---

##  Project Objectives

- Design and model a 6-DOF serial robotic manipulator
- Perform forward and inverse kinematic analysis
- Conduct dynamic modeling using Lagrange and Newton-Euler methods
- Implement adaptive controllers (PD, Impedance Control)
- Develop and compare path planning algorithms
- Validate through simulation in MATLAB/Simulink/Simscape environment

---

## 🤖 Robot Specifications

- **Configuration:** 6-DOF serial manipulator
- **Joint Types:** 5 revolute joints + 1 prismatic joint
- **Modeling:** Modified Denavit-Hartenberg (MDH) convention
- **Platform:** MATLAB/Simulink with Simscape Multibody

### Robot Structure

![Robot in Simscape](images/figure_01_robot_simscape.png)  
*Figure 1: 6-DOF robot model in Simscape environment*

---

## 📦 Project Structure

### Simulink Models
- **`my_robot_6.slx`** - Main Simscape model of the 6-DOF robot
- **`my_robot3.slx`** - Alternative robot model

### MATLAB Implementation Files

#### Kinematics & Dynamics
- `Q2_robotics.m` - Denavit-Hartenberg parameter definition and transformation matrices
- `Q3_robotics.m` - Forward kinematics implementation
- `Q4_robotics.m` - Inverse kinematics solutions
- `Q5_robotics.m` - Jacobian matrix computation and singularity analysis
- `Q6_robotics.m` - Velocity kinematics and differential motion

#### Control Systems
- `Q7_robotics.m` - PD controller implementation
- `Q7_b_robotics.m` - Advanced control strategies (Part B)
- `Q12_robotics.m` - Adaptive control and impedance control comparison

#### Path Planning & Optimization
- `Q8_numeric.m` - Numerical methods for trajectory generation
- `Q8_pieper.m` - Pieper's inverse kinematics solution
- `Q11_two_point.m` - Point-to-point trajectory planning
- `Q11_three_point.m` - Multi-point trajectory optimization

#### Integrated Analysis
- `Q9_robotics.m` - Dynamic simulation and validation
- `Q10_and_13_and_14_robotics.m` - Comprehensive analysis including:
  - Impedance control implementation
  - Path optimization algorithms comparison
  - Performance evaluation and results analysis

---

## 🔧 Methodologies

### 1. Kinematic Analysis
- **Forward Kinematics:** Homogeneous transformation matrices using MDH parameters
- **Inverse Kinematics:** Analytical (Pieper's) and numerical solutions
- **Jacobian Analysis:** Velocity mapping and singularity detection

### 2. Dynamic Modeling
- **Lagrange Formulation:** Energy-based dynamic model derivation
- **Newton-Euler Method:** Recursive inverse dynamics computation
- **Validation:** Comparison of both methods for accuracy verification

### 3. Control Strategies
- **PD Control:** Proportional-Derivative joint-space control
- **Impedance Control:** Force-position interaction control
- **Adaptive Control:** Parameter adaptation for uncertain dynamics

### 4. Path Planning Algorithms
- **Point-to-Point:** Minimum time and smooth trajectory generation
- **Multi-Point Optimization:** Via-point trajectory planning
- **Algorithm Comparison:** Performance metrics including execution time, energy consumption, path smoothness, and tracking accuracy

---

## 🚀 Getting Started

### Prerequisites
- MATLAB R2020a or later (recommended)
- Simulink
- Simscape Multibody Toolbox
- Robotics System Toolbox (optional)

### Installation
1. Clone this repository to your local machine
2. Open MATLAB and navigate to the project directory
3. Add all folders to MATLAB path

### Running Simulations

**For Kinematic Analysis:**
```matlab
run('Q3_robotics.m')  % Forward kinematics
run('Q4_robotics.m')  % Inverse kinematics