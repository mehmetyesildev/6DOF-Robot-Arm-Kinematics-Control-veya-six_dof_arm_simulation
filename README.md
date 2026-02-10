# Real-Time Control Software – ROS-Based Simulation Case Study

> **Computer Engineering Perspective:** A software-focused control and simulation project using a 6-DoF robotic arm as a testbed for real-time systems.

This repository presents a **software-oriented control system implementation** built on **ROS Melodic**, **MoveIt!**, and **Gazebo**. Rather than focusing on mechanical design, the project emphasizes:
* **Real-time control loops (100Hz)**
* **Numerically stable matrix computations (SVD)**
* **Deterministic execution of motion algorithms**

---

## 🎥 Trajectory Tracking Demonstrations

The following high-resolution simulation outputs demonstrate the performance of the implemented control algorithms. Each trajectory is computed in real-time using the **Moore-Penrose Inverse Differential Kinematics (IDK)** solver.

| Circular Trajectory | Sequential Path Tracking | Sinusoidal Z-Axis Tracking |
| :---: | :---: | :---: |
| ![Circular](./media/demo_circular.gif) | ![Square](./media/demo_square_ultra_crop.gif) | ![Sinüzoidal](./media/demo_sinusoidal.gif) |
| *Gerono Lemniscate* | *Square, Circle, Ellipse & Infinity* | *Dynamic Z-Axis Control* |

> **Note:** The visuals have been cropped to focus strictly on the robot's workspace, highlighting the **numerical stability** even near singularities.

---

## 🛠️ System Architecture & Dependencies

The system is designed with modularity in mind, separating high-level trajectory planning from low-level joint control.

### System Diagram
*(You can add a simple Mermaid diagram or an image here later. For now, the text description suffices.)*

### Dependencies & Prerequisites
* **OS:** Ubuntu 18.04 (Recommended)
* **Middleware:** ROS Melodic
* **Physics Engine:** Gazebo 9.x
* **Linear Algebra:** Eigen3
* **Kinematics:** KDL (Kinematics and Dynamics Library)

---

## 🧠 Technologies & Tools

| Category | Tools & Libraries |
| :--- | :--- |
| **Frameworks** | ROS Melodic, MoveIt! |
| **Simulation** | Gazebo, RViz |
| **Languages** | C++ (C++11/14 Standard) |
| **Math & Kinematics** | Eigen (SVD, Matrix Ops), KDL |
| **Control Strategy** | `ros_control`, `JointTrajectoryController` |
| **SWE Principles** | OOP, Real-Time Constraints, Numerical Stability |

---

## 📐 Mathematical Foundation

### 1. Trajectory Generation (Lemniscate)
Cartesian trajectories are generated using parametric equations to ensure smooth $C^2$ continuity:

$$x(t) = A \sin(t), \quad y(t) = B \sin(t)\cos(t)$$

### 2. Inverse Differential Kinematics (IDK)
To handle kinematic redundancy and avoid singularities, the **Moore–Penrose Pseudoinverse** is employed:

$$\dot{q} = J^{\dagger} \dot{x}$$

**Key Implementation Detail:** The Jacobian pseudoinverse is computed via **Singular Value Decomposition (SVD)** using the `Eigen` library, filtering out small singular values to prevent unstable velocities.

---

## 🚀 How to Run

Follow these steps to reproduce the simulation environment:

**1. Build the Workspace**
```bash
cd ~/catkin_ws
catkin_make
source devel/setup.bash
```
**2. Launch Simulation**
   ```bash
roslaunch robot_kol_moveit_config demo_gazebo.launch
```
**3. Run Control Node**
```bash
rosrun robot_kol cember_ciz_node
``` 
----

👤 Author

Mehmet Yeşil
Computer Engineer – Backend & Systems-Oriented Software
