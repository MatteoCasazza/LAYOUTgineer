"""Immutable optional image payload for structured model generators."""
from dataclasses import dataclass


@dataclass(frozen=True)
class ImageAttachment:
    data: bytes
    mime_type: str = "image/png"

    def __post_init__(self):
        if (type(self.data) is not bytes or not self.data.startswith(b"\x89PNG\r\n\x1a\n")
                or self.mime_type != "image/png"):
            raise ValueError("Attachment must be immutable PNG bytes with MIME image/png.")
