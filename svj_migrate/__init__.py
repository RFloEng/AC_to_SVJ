"""The SVJ standard's suspension migration (corner section -> bodies, joints, elements),
vendored from RFloEng/SVJ-standard-vehicle-json tools/ (commit fa153f7, Apache-2.0)."""
from .migrate_suspension import migrate

__all__ = ["migrate"]
