# Master-Slave Robotic System (AI + Simulation)

## Overview
This project simulates a master-slave robotic system using PyBullet. The system performs automated pick-and-place tasks using inverse kinematics and logs data to PostgreSQL.

## Features
- Master-Slave robot control
- Pick and place automation
- Object reach detection
- Database logging (PostgreSQL)
- Data generation for training (CSV)

## Tech Stack
- Python
- PyBullet
- NumPy
- PostgreSQL (psycopg2)

## How It Works
The master robot controls movement, and the slave robot executes tasks like picking objects and placing them into a box using inverse kinematics.

## How to Run

1. Install dependencies:

pip install -r requirements.txt


2. Run simulation:

python fast_master_slaves.py

