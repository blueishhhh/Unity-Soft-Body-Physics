# Unity Soft Body Physics Simulation

A Unity physics simulation project implementing deformable 3D objects using a particle-based spring system and custom collision handling.

## Features

- **Soft Body Simulation:** Represents 3D meshes using particles connected by springs.
- **Mesh Deformation:** Simulates deformation through spring forces, damping, and particle movement.
- **Collision Detection:** Handles collisions between soft bodies and applies deformation based on impact.
- **Physical Properties:** Simulates mass, density, gravity, free fall, and horizontal wind effects.
- **Collision Response:** Implements bouncing, reaction forces, friction, and energy calculations.
- **Visualization:** Provides Gizmos for displaying particles and spring connections.

## Scripts

| Script | Description |
|---|---|
| `DampedSpringMeshBuilder` | Builds the particle-spring system from mesh geometry and handles deformation. |
| `SoftBodyCollisionHandler` | Detects collisions between soft bodies and applies collision responses. |
| `Physical` | Handles physical properties, gravity, movement, wind, and collision response. |

## Technologies

- Unity
- C#
- Unity Physics and Mesh API

## Overview

The project explores deformable body simulation by combining particle-based modeling, damped spring forces, mesh deformation, and custom collision handling.
