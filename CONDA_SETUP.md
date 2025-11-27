# Conda Environment Setup

## Create and Activate Environment

### Option 1: Using environment.yml (Recommended)

```bash
# Create the environment
conda env create -f environment.yml

# Activate the environment
conda activate arm_ik
```

### Option 2: Manual creation

```bash
# Create environment with Python 3.10
conda create -n arm_ik python=3.10 numpy pyyaml -c conda-forge -y

# Activate environment
conda activate arm_ik

# Install remaining packages via pip
pip install pybullet pin-pink qpsolvers loop-rate-limiters
```

## Verify Installation

```bash
# Activate environment first
conda activate arm_ik

# Run verification script
python test_setup.py
```

### If packages fail to install:
```bash
# Try installing with pip in the conda environment
conda activate arm_ik
pip install -r requirements.txt
```

### Check which environment is active:
```bash
conda env list
# The active environment has an asterisk (*)
```
