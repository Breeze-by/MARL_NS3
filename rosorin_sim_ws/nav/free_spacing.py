"""Deployment comparison: separate new and committed targets by both arrival disks."""
from nav.finish import Explorer as FinishExplorer
from nav.traffic import GAP


class Explorer(FinishExplorer):
    def __init__(self,starts):
        super().__init__(starts)
        # Apply before F1 ranking and to simultaneous A2/C0 assignments.
        # This is an endpoint condition only. Keep live path/traffic checks.
        self.alloc.goal_separation_m=GAP+2*self.alloc.navigation_goal_tolerance_m
