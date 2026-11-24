"""Legacy box-transport randomization facade.

Production task plugins own episode randomization.  This explicit facade preserves
historical diagnostic imports without coupling the generic launcher to box terms.
"""

from .tasks.box_randomization import randomize_episode

__all__ = ["randomize_episode"]
