"""Shared robot model contracts and asset paths."""
from pathlib import Path

# Both source and installed packages keep models/ beside python/.
MODELS = Path(__file__).resolve().parents[2] / 'models'
