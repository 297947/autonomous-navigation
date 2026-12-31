"""Synchronous provider adapter and bounded, read-only advisory calls."""

from math import isfinite
from queue import Empty, Queue
from threading import BoundedSemaphore, Thread

from pydantic import BaseModel

from shipnav.llm.client import LLMClient

# Hung provider threads cannot take tools or workflow state with them.
_SLOTS = BoundedSemaphore(4)


class ChatAdapter:
    """Inject a configured chat model supporting LangChain structured output."""

    def __init__(self, model):
        self.model = model

    def generate_structured(self, system_prompt: str, user_content: str, output_schema: type):
        return self.model.with_structured_output(output_schema).invoke(
            [("system", system_prompt), ("human", user_content)]
        )


def _attempt(client, prompt, payload, schema, timeout):
    result = Queue(maxsize=1)

    def invoke():
        try:
            raw = client.generate_structured(prompt, payload, schema)
            if isinstance(raw, BaseModel):
                raw = raw.model_dump()
            result.put((schema.model_validate(raw, strict=True), "ok"))
        except Exception as exc:
            result.put((None, type(exc).__name__))
        finally:
            _SLOTS.release()

    if not _SLOTS.acquire(blocking=False):
        return None, "busy"
    try:
        Thread(target=invoke, daemon=True).start()
    except RuntimeError:
        _SLOTS.release()
        return None, "busy"
    try:
        return result.get(timeout=timeout)
    except Empty:
        return None, "timeout"


def advise(client: LLMClient | None, prompt, payload, schema, timeout=5.0):
    """At most two attempts. Late results remain in an isolated, discarded queue."""
    if not isfinite(timeout) or not 0 < timeout <= 120:
        raise ValueError("invalid advisory timeout")
    if client is None:
        return None, ()
    history = []
    for _ in range(2):
        value, outcome = _attempt(client, prompt, payload, schema, timeout)
        history.append(outcome)
        if value is not None or outcome == "busy":
            break
    return value, tuple(history)
