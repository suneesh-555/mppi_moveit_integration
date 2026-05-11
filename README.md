# 🚀 MPPI + MoveIt2: Autonomous Mobile Manipulation

[![ROS2](https://img.shields.io/badge/ROS2-Humble-34a853?style=flat-square&logo=ros)](https://docs.ros.org/en/humble/)
[![C++](https://img.shields.io/badge/C++-17-00599C?style=flat-square&logo=cplusplus)](https://isocpp.org/)
[![License](https://img.shields.io/badge/License-MIT-yellow.svg?style=flat-square)](LICENSE)
[![GitHub](https://img.shields.io/badge/GitHub-Repository-181717?style=flat-square&logo=github)](https://github.com/suneesh-555/mppi_moveit_integration)

**A complete ROS2-based mobile manipulation system combining Model Predictive Path Integral (MPPI) control for autonomous navigation with MoveIt2 for robotic arm manipulation.**

---

## 📖 Table of Contents
- [Project Overview](#project-overview)
- [Key Features](#key-features)
- [System Architecture](#system-architecture)
- [What We Built](#what-we-built)
- [Technical Achievements](#technical-achievements)
- [Demo](#demo)
- [Installation](#installation)
- [Usage](#usage)
- [Project Structure](#project-structure)
- [Results & Benchmarks](#results--benchmarks)
- [Future Work](#future-work)
- [References](#references)

---

## 🎯 Project Overview

This project implements a **complete autonomous mobile manipulation system** that integrates two state-of-the-art robotics frameworks:

| Component | Technology | Function |
|-----------|------------|----------|
| **Mobile Base Navigation** | MPPI Controller | Sampling-based optimal control for obstacle avoidance |
| **Arm Manipulation** | MoveIt2 | Motion planning, inverse kinematics, trajectory execution |
| **Hardware Abstraction** | ROS2 Control | Real-time joint trajectory execution |

### The Problem We Solved
Mobile robots need to both **navigate** through cluttered environments AND **manipulate** objects. This requires seamless integration between:
- **Base navigation** (avoiding obstacles while reaching goal positions)
- **Arm planning** (computing collision-free joint trajectories for pick-and-place)

### Our Solution
We built a unified ROS2 system where:
- **MPPI** handles real-time base control with 1024 sampled trajectories per iteration
- **MoveIt2** plans optimal arm motions using OMPL's RRTConnect algorithm
- Both share a common robot description (URDF) and coordinate through ROS2 actions

---

## ✨ Key Features

### 🔹 MPPI Navigation Controller
- **Sampling-based optimization** - No gradient computation required
- **Real-time performance** - 38ms average compute time with 1024 samples
- **Parallel trajectory rollouts** - OpenMP acceleration
- **Adaptive cost function** - Balances goal attraction, obstacle avoidance, and smoothness
- **RViz visualization** - Live display of sampled trajectories with color-coded costs

### 🔹 MoveIt2 Arm Manipulation
- **Inverse kinematics solver** - KDL plugin for real-time IK
- **OMPL motion planners** - RRTConnect, RRTstar, PRMstar
- **Planning scene monitoring** - Dynamic obstacle avoidance
- **Trajectory smoothing** - CHOMP optimization pipeline
- **Interactive RViz interface** - Drag-and-drop goal pose planning

### 🔹 Mobile Manipulation Integration
- **Unified URDF** - Complete robot description (base + 3-DOF arm + gripper)
- **Separate planning groups** - Independent control for base and arm
- **Collision-aware coordination** - Arm avoids self-collision with base
- **Modular launch system** - Launch navigation, manipulation, or both

---

## 🏗️ System Architecture
# mppi_moveit_integration
MPPI controller integrated with MoveIt2 for mobile manipulation - ROS2 Humble   
