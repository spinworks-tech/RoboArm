"""Who puts the next object on the table. The learning loop only calls reset(world); the world is a PushEnv
(or the arm-model world, or later the real arm) with a clock in seconds and a reset() that gives a new object.

  SimHuman       a perfect human in the simulator: takes the old object off, puts a new one down in a random
                 pose in the arm's reach, in `wait_s` seconds (counted on the world's clock, no real waiting)
  AskHuman       the real thing: says what to do and waits for Enter (the real arm, later)
  (the SO-ARM102 pick-and-place resetter comes later, same interface)
"""


class Resetter:
    count = 0

    def reset(self, world):
        raise NotImplementedError


class SimHuman(Resetter):
    def __init__(self, wait_s: float = 3.0):
        self.wait_s = wait_s
        self.count = 0

    def reset(self, world):
        world.clock += self.wait_s
        world.reset()
        self.count += 1


class AskHuman(Resetter):
    """For the real arm: the arm rests, the person swaps the object, presses Enter."""

    def __init__(self, ask=input, say=print):
        self.ask, self.say, self.count = ask, say, 0

    def reset(self, world):
        self.say("The arm is resting. Take the object off the table, put a new one down, then press Enter.")
        self.ask("")
        world.reset_from_camera() if hasattr(world, "reset_from_camera") else world.reset()
        self.count += 1
