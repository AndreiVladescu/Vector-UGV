"""What the radio's Sentinel and e-stop switches ask gait_node for, and when to ask again.

A switch counts once it moves; its position at start-up only does for an e-stop that's already
on. A request stays open until gait_node has answered it: the service may not be up yet. The
e-stop is repeated for as long as its switch is on, so a restarted gait_node gets it too."""


class Switches:
    RETRY_S, HOLD_S = 0.5, 1.0

    def __init__(self):
        self.pos = {}
        self.open = {}  # name -> position not answered yet
        self.sent = {}  # name -> time of the last request

    def update(self, name, high):
        """True if that is a new command."""
        if self.pos.get(name) == high:
            return False
        first = name not in self.pos
        self.pos[name] = high
        if first and not (name == 'estop' and high):
            return False
        self.open[name] = high
        self.sent.pop(name, None)
        return True

    def due(self, t):
        """[(name, high)] to send now."""
        out = []
        for name, high in self.pos.items():
            wait = self.RETRY_S if name in self.open else self.HOLD_S if name == 'estop' and high else None
            if wait is not None and t - self.sent.get(name, -1e9) >= wait:
                self.sent[name] = t
                out.append((name, high))
        return out

    def answered(self, name, high, success):
        """gait_node refuses to wake for a reason (e-stop on, not sitting), so that isn't retried:
        it would stand up by itself later. Sitting down and the e-stop are."""
        if self.open.get(name) == high and (success or (name == 'sentinel' and not high)):
            del self.open[name]
