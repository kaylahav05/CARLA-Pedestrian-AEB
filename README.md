# CARLA-Pedestrian-AEB
A pedestrian-aware Automatic Emergency Braking (AEB) system developed in CARLA

## Built With

Python

CARLA 0.9.16

Ultraytics YOLO

NumPy

OpenCV

## Features

**Simulation:** Configurable pedestrian crossing scenarios based on NHTSA FMVSS No. 127 testing procedures, supporting varying vehicle speeds, pedestrian speeds, and starting positions.

**Pedestrian Detection:** Real-time pedestrian detection using a pretrained YOLO model and RGB camera, combined with simulation ground-truth data to determine pedestrian position relative to the vehicle.

**Risk Assessment:** Continuous evaluation of potential pedestrian collisions using vehicle speed, pedestrian distance, travel path, and time to collision.

**Vehicle Control:** Automatic emergency braking based on collision risk and dynamically calculated deceleration requirements to prevent or mitigate pedestrian collisions.

**Data Collection:** Relevant simulation and performance metrics are recorded at each simulation tick and exported to a CSV file.

## Getting Started

Follow the instructions below to configure the simulation environment and run the PAEB system locally.

### Prerequisites

- Windows 11 (64-bit)
- Python 3.11.5
- CARLA 0.9.16
- pip 26.3

CARLA download instructions can be found here: https://carla.readthedocs.io/en/latest/download/

### Installation

#### 1. Clone the Repository

```bash
git clone [REPOSITORY URL]
cd [REPOSITORY NAME]
```

#### 2. Create a Virtual Environment

```bash
python -m venv .venv
```

Activate the virtual environment:

```powershell
.venv\Scripts\Activate.ps1
```

#### 3. Install Dependencies

Upgrade pip:

```bash
python -m pip install --upgrade pip
```

Install the required Python dependencies:

```bash
python -m pip install -r requirements.txt
```

### Running the Simulation

#### 1. Launch the CARLA Simulator

Navigate to the extracted CARLA installation directory
and launch:

```powershell
.\CarlaUE4.exe
```

Wait for the simulator to finish loading.

#### 2. Run the PAEB Application

Open a separate terminal in the project directory.
Ensure that the virtual environment is activated.

```bash
python main.py
```

#### 3. View Simulation Results

The application executes the configured pedestrian crossing scenario, performs pedestrian detection, evaluates collision risk, and applies emergency braking when required.

Simulation and performance data are recorded throughout the scenario and exported to a CSV file for analysis.
