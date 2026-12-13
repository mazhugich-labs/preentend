"""Configurable, ROS-independent scan processing and stage plugin API."""
from .api import ProcessingState, Stage, StageContext

__all__ = ['ProcessingState', 'Stage', 'StageContext']
