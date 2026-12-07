"""Where the batch ego's pose comes from (issue 204), the counterpart of seats' pose_source (#202).

- `sensors` (the default): the car's GNSS receiver (`scensim_batch.gnss`) and the pose filter
  (`scensim_batch.pose_filter`), per slot, fed from the batch's state each frame (`SensedPose`);
- `truth_debug`: the batch's own state, the car's true pose. A debug option: only a project whose
  settings say `purpose: debug` may use it (the project file seats read,
  `scensim.project.debug_purpose`), and its runs are marked `pilot_truth_pose`.

A part that reads the truth and has no sensed form yet (the batch's walker for aeb_ttc, #225;
the drift task's state, #226) is refused outside `purpose: debug` (`require_debug`), naming its
issue, and its runs are marked debug.
"""
import torch

from scensim_batch.gnss import GnssModel
from scensim_batch.pose_filter import BatchPoseFilter

POSE_SOURCES = ("sensors", "truth_debug")


def debug_purpose(project) -> bool:
    """The project's settings say `purpose: debug` (seats' rule, scensim.project); None: no."""
    if project is None:
        return False
    from scensim import project as projectmod
    return projectmod.debug_purpose(project)


def pose_source(project, given=None) -> str:
    """The ego's pose source: `given` (default sensors), truth_debug only in a debug project."""
    source = given or "sensors"
    if source not in POSE_SOURCES:
        raise ValueError(f"pose_source {source!r}: sensors or truth_debug")
    if source == "truth_debug" and not debug_purpose(project):
        raise ValueError("pose_source truth_debug drives on the car's true pose (a debug "
                         f"option): only a project whose settings say purpose: debug "
                         f"({project or 'no project given'})")
    return source


def require_debug(project, what, issue):
    """Refuse `what` (a part on the truth with no sensed form yet) outside purpose: debug."""
    if not debug_purpose(project):
        raise ValueError(f"{what}: a debug run, only in a project whose settings say purpose: "
                         f"debug ({project or 'no project given'}), until #{issue} lands")


class SensedPose:
    """The GNSS receiver and the pose filter for N slots: called each frame with the batch's
    true base_link state, it returns the filter's estimate (`pose_filter.Estimate`), whose
    `valid` is False until a slot's filter starts. Frames must come in stamp order per slot."""

    def __init__(self, seeds, lever=(0.0, 0.0, 0.0), mount_yaw=0.0, dtype=torch.float64,
                 device=None, **gnss):
        self.gnss = GnssModel(seeds, lever=lever, mount_yaw=mount_yaw, dtype=dtype,
                              device=device, **gnss)
        self.filter = BatchPoseFilter(len(seeds), lever=lever, mount_yaw=mount_yaw,
                                      dtype=dtype, device=self.gnss.device)

    def reset(self, mask, seeds=None):
        """Forget the masked slots' filters; `seeds` [N], when given, the masked slots' new
        receiver seeds (a new episode, a new noise draw)."""
        mask = mask.to(self.gnss.device)
        self.filter.reset(mask)
        if seeds is not None:
            self.gnss.seeds = torch.where(mask, seeds.to(self.gnss.device, torch.int64),
                                          self.gnss.seeds)

    def __call__(self, t_ns, x, y, z, yaw, v, v_lat, yaw_rate):
        r = self.gnss.measure(t_ns, x, y, z, yaw)
        return self.filter.frame(t_ns.to(self.gnss.device), v, v_lat, yaw_rate,
                                 heading=(r.heading, r.yaw, r.var_yaw),
                                 fix=(r.fix, r.x, r.y, r.z, r.var_xy))
