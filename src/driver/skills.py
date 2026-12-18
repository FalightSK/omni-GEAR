"""Operators for binding an explicit series of hand actions to measured contacts."""
from __future__ import annotations

from collections.abc import Awaitable, Callable
from dataclasses import dataclass

Arms = tuple[str, ...]
Step = tuple[str, Arms]
Operator = Callable[[Arms], Awaitable[None]]


class Halt(Exception):
    """Stop before the next primitive if current feedback invalidates the goal."""


@dataclass
class Skills:
    approach: Operator
    close: Operator
    lift: Operator
    carry: Operator
    lower: Operator
    release: Operator
    withdraw: Operator

    async def perform(self, schedule: tuple[Step, ...], *, carrying: Arms = ()):
        """Dispatch authorized effects. Movement stops immediately on a failed prerequisite."""
        held = set(carrying)
        for op, arms in schedule:
            if not arms or len(set(arms)) != len(arms):
                raise Halt("invalid hand group")
            if op == "pick" and held.isdisjoint(arms):
                await self.approach(arms)
                await self.close(arms)
                await self.lift(arms)
                held.update(arms)
            elif op == "place" and held.issuperset(arms):
                await self.carry(arms)
                await self.lower(arms)
                await self.release(arms)
                held.difference_update(arms)
                await self.withdraw(arms)
            else:
                raise Halt("unresolved operation order")
        if held:
            raise Halt("still holding")
