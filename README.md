# VFC-Adaptive-PSO: Adaptive Particle Swarm Optimization for Vehicular Fog Computing

## Overview

This repository contains the MATLAB implementation of the **Adaptive Particle Swarm Optimization (PSO)-based Partial Multitask Offloading Strategy** for Vehicular Fog Computing (VFC) systems, as described in the paper:

> **A metaheuristic study: A partial multitask offloading strategy for vehicular fog computing based on adaptive particle swarm optimization**  
> *Authors*: Fuqi Zhang, Huilin Jiang, Fu Liu, Yujia Liu, Yueqi Guan, and Xiaoyi Ren
> *Submitted to*: Computer Communications

The proposed method optimizes task offloading decisions in vehicle-fog-cloud scenarios by adaptively balancing computational load and minimizing latency through a novel inertia-weight adaptation mechanism.

---

## Key Features

- **Adaptive Inertia Weight PSO**: Dynamic adjustment based on population fitness feedback
- **Three-Tier Offloading Model**: Local computing + RSU + Vehicle fog nodes
- **Distance-Optimal Fog Node Selection**: Algorithm 1 for efficient neighbor selection

---

## System Requirements

### Software Dependencies
- **MATLAB**: Version R2022a or later (tested on R2022a)
- **Required Toolboxes**:
  - Parallel Computing Toolbox (Version 7.6+)
  - Optimization Toolbox (Version 9.3+)
  - Statistics and Machine Learning Toolbox (Version 12.3+)

### Hardware Recommendations
- **CPU**: Multi-core processor (Intel i7 or equivalent)
- **RAM**: 16 GB or higher
- **OS**: Windows 10/11 (64-bit) or Linux/macOS with MATLAB support

---

## Random Seed Configuration Strategy

To ensure the reproducibility of the simulation results, a fixed random seed strategy is adopted in this study. Specifically, at the beginning of each simulation run, the global random seed is initialized using MATLAB’s rng function. A seed value of 42 is used for the main experiments, while different seed values are adopted for comparative experiments. The specified random seed governs all stochastic processes in the simulation. These processes include the random initialization of vehicle positions and velocities, the random generation of task data sizes and CPU cycle requirements, the random initialization of PSO particles, and the stochastic components involved in the PSO velocity update. Furthermore, to evaluate the robustness of the proposed algorithm, each experimental configuration is independently repeated five times using seed values ranging from 42 to 46, and the average results are reported.

---

## Hardware Configuration and Thread Settings in Multicore Experiments

The multicore parallel computing experiments involve large-scale particle swarm optimization computations and are accelerated using the MATLAB Parallel Computing Toolbox. In the adopted thread allocation strategy, the fitness evaluation of particles is parallelized using a parfor loop with eight worker threads. Subsequently, simulations of different algorithmic schemes are executed serially in separate MATLAB instances to avoid resource contention. In addition, the MATLAB graphical user interface is disabled to reduce runtime overhead. Finally, a single-program multiple-data (SPMD) paradigm is employed for large-scale data processing, and memory preallocation is applied to mitigate the impact of dynamic memory expansion.

## Repository Structure
