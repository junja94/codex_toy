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

## Run Demo

```bash
# Make sure environment is activated
conda activate arm_ik

# Run the demo
python demo.py --urdf simple_6dof_arm.urdf
```

## Update Environment

If you need to update dependencies:

```bash
# Update from environment.yml
conda env update -f environment.yml --prune

# Or update specific packages
conda activate arm_ik
pip install --upgrade pybullet pin-pink
```

## Remove Environment

If you want to remove the environment:

```bash
conda deactivate
conda env remove -n arm_ik
```

## Export Your Environment

To share your exact environment:

```bash
# Export to file
conda env export > environment_lock.yml

# Or export only manually installed packages
conda env export --from-history > environment_minimal.yml
```

## Troubleshooting

### If conda is not found:
```bash
# Initialize conda for your shell
conda init bash
# Then restart your terminal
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
