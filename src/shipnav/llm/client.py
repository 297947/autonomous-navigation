from typing import Any, Protocol


class LLMClient(Protocol):
    """Provider-neutral interface shared by the three role-specialized agents."""

    def generate_structured(
        self,
        system_prompt: str,
        user_content: str,
        output_schema: type,
    ) -> Any:
        """Return a value validated against output_schema."""
        ...
