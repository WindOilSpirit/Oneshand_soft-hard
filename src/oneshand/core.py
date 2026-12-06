"""Task-independent, synchronous experiment loop."""
from dataclasses import asdict, dataclass
from math import isfinite
from numbers import Real
from typing import Callable, Mapping, NamedTuple, Protocol

Values = dict[str, float]
Action = Mapping[str, float]


@dataclass(frozen=True)
class Channel:
    low: float
    high: float
    default: float
    unit: str
    mode: str

    def __post_init__(self):
        if not all(map(isfinite, (self.low, self.high, self.default))):
            raise ValueError("action limits and defaults must be finite")
        if not self.low <= self.default <= self.high:
            raise ValueError("action default must be within its limits")


class Simulator(Protocol):
    physics_hz: int
    channels: Mapping[str, Channel]

    def reset(self, scenario: Mapping[str, float]) -> Values: ...
    def tick(self, action: Action) -> Values: ...


@dataclass(frozen=True)
class Status:
    events: tuple[str, ...] = ()
    success: bool = False
    terminated: bool = False
    reason: str | None = None


class Task(Protocol):
    def reset(self, seed: int, scenario: Mapping[str, float] | None) -> Values: ...
    def observe(self, truth: Mapping[str, float], time_s: float) -> Values: ...
    def signals(self, time_s: float) -> Values: ...
    def inspect(self, truth: Mapping[str, float], time_s: float) -> Status: ...
    def reward(self, truth: Mapping[str, float], time_s: float,
               action: Action, previous: Action) -> float: ...
    def finish(self) -> Status: ...


class Controller(Protocol):
    def reset(self, seed: int) -> None: ...
    def act(self, observation: Mapping[str, float], step: int,
            time_s: float) -> Action | None: ...


class Transition(NamedTuple):
    observation: Values
    reward: float
    terminated: bool
    truncated: bool


Record = Callable[[dict], None]


class Environment:
    def __init__(self, simulator: Simulator, task: Task, control_hz: int,
                 control_steps: int, record: Record | None = None):
        if any(type(value) is not int for value in (control_hz, simulator.physics_hz, control_steps)):
            raise ValueError("rates and control_steps must be integers")
        if control_hz <= 0 or simulator.physics_hz <= 0 or simulator.physics_hz % control_hz:
            raise ValueError("physics_hz must be a positive multiple of control_hz")
        if control_steps < 1:
            raise ValueError("control_steps must be positive")
        self.simulator = simulator
        self.task = task
        self.substeps = simulator.physics_hz // control_hz
        self.control_steps = control_steps
        self.record = record
        self.done = True

    @property
    def time_s(self) -> float:
        return self.tick / self.simulator.physics_hz

    def _emit(self, kind: str, **data):
        if self.record is not None:
            self.record(dict(kind=kind, tick=self.tick, time_s=self.time_s, **data))

    def reset(self, seed: int, scenario: Mapping[str, float] | None = None) -> Values:
        self.done = True
        sampled = self.task.reset(seed, scenario)
        self.truth = dict(self.simulator.reset(sampled))
        self.tick = self.control_step = 0
        self.action = {name: channel.default for name, channel in self.simulator.channels.items()}
        self.observation = self.task.observe(self.truth, self.time_s)
        self._emit("reset", seed=seed, scenario=sampled, truth=self.truth,
                   signals=self.task.signals(self.time_s), observation=self.observation,
                   default_action=self.action)
        self.done = False
        return dict(self.observation)

    def step(self, action: Action | None) -> Transition:
        if self.done:
            raise RuntimeError("reset the environment before calling step")
        previous = self.action.copy()
        requested = None if action is None else dict(action)
        for name, value in (requested or {}).items():
            channel = self.simulator.channels.get(name)
            if (channel is None or not isinstance(value, Real)
                    or isinstance(value, bool) or not isfinite(value)):
                raise ValueError(f"invalid command channel or value: {name}={value}")
        self._emit("control", step=self.control_step, observation=self.observation,
                   requested=requested)
        for name, value in (requested or {}).items():
            channel = self.simulator.channels[name]
            self.action[name] = min(channel.high, max(channel.low, float(value)))
        self._emit("applied", step=self.control_step, action=self.action.copy())
        self.control_step += 1
        try:
            return self._advance(previous)
        except BaseException:
            self.done = True
            raise

    def _advance(self, previous: Action) -> Transition:
        status = Status()
        for _ in range(self.substeps):
            self.truth = dict(self.simulator.tick(self.action))
            self.tick += 1
            status = self.task.inspect(self.truth, self.time_s)
            self._emit("physics", step=self.control_step - 1, truth=self.truth,
                       signals=self.task.signals(self.time_s), status=asdict(status))
            if status.terminated:
                break
        truncated = self.control_step == self.control_steps and not status.terminated
        self.done = status.terminated or truncated
        self.observation = self.task.observe(self.truth, self.time_s)
        reward = self.task.reward(self.truth, self.time_s, self.action, previous)
        self._emit("transition", observation=self.observation, reward=reward,
                   terminated=status.terminated, truncated=truncated)
        if self.done:
            final = status if status.terminated else self.task.finish()
            self._emit("end", **asdict(final))
        return Transition(dict(self.observation), reward, status.terminated, truncated)


def run_episode(env: Environment, controller: Controller, seed: int,
                scenario: Mapping[str, float] | None = None) -> None:
    controller.reset(seed)
    observation = env.reset(seed, scenario)
    while not env.done:
        action = controller.act(observation, env.control_step, env.time_s)
        observation = env.step(action).observation
