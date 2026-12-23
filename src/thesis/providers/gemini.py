import json
import time

from google import genai
from google.genai import errors, types


TRANSIENT_STATUS_CODES = {
    429,
    500,
    502,
    503,
    504,
}


class GeminiStructuredGenerator:
    """
    Thin Gemini structured-output adapter.

    Responsibilities:
        - call Gemini;
        - request JSON structured output;
        - apply model/temperature/seed configuration;
        - retry transient API errors;
        - return parsed structured data.

    It does not know anything about:
        - industrial kitting;
        - optimization;
        - VLM refinement;
        - candidate evaluation.
    """

    def __init__(
        self,
        *,
        model,
        temperature,
        api_max_attempts=4,
        api_retry_seconds=2.0,
        api_key=None,
        client=None,
        sleep_fn=time.sleep,
        telemetry_enabled=False,
        clock_fn=time.perf_counter,
    ):
        self.model = str(
            model
        )

        self.temperature = float(
            temperature
        )

        self.api_max_attempts = int(
            api_max_attempts
        )

        self.api_retry_seconds = float(
            api_retry_seconds
        )

        if self.api_max_attempts <= 0:
            raise ValueError(
                "api_max_attempts must be positive."
            )

        if self.api_retry_seconds < 0.0:
            raise ValueError(
                "api_retry_seconds must be non-negative."
            )

        if client is not None:
            self.client = client
        elif api_key is not None:
            self.client = genai.Client(
                api_key=api_key
            )
        else:
            self.client = genai.Client()

        self.sleep_fn = sleep_fn
        self.telemetry_enabled = bool(telemetry_enabled)
        self.clock_fn = clock_fn
        self.last_generate_telemetry = None

    def generate(
        self,
        *,
        prompt,
        response_schema,
        seed,
        attachment=None,
    ):
        # Telemetry is a side channel; the structured return value is unchanged.
        self.last_generate_telemetry = None
        if not self.telemetry_enabled:
            return self._generate(
                prompt=prompt, response_schema=response_schema,
                seed=seed, attachment=attachment)

        started = self.clock_fn()
        telemetry = {
            "elapsed_wall_time_s": 0.0,
            "total_attempts": 0,
            "retries": 0,
            "backoff_seconds": [],
            "retryable_errors": [],
            "outcome": "failure",
        }
        self.last_generate_telemetry = telemetry
        try:
            result = self._generate(
                prompt=prompt, response_schema=response_schema,
                seed=seed, attachment=attachment)
            telemetry["outcome"] = "success"
            return result
        finally:
            telemetry["elapsed_wall_time_s"] = self.clock_fn() - started

    def _generate(self, *, prompt, response_schema, seed, attachment=None):
        # Build once so every transient retry uses the exact same parts.
        contents = prompt
        if attachment is not None:
            from thesis.llm.image_attachment import ImageAttachment
            if not isinstance(attachment, ImageAttachment):
                raise ValueError("Expected an ImageAttachment.")
            contents = [prompt, types.Part.from_bytes(
                data=attachment.data, mime_type=attachment.mime_type)]
        response = None

        for attempt in range(
            1,
            self.api_max_attempts + 1,
        ):
            try:
                if self.last_generate_telemetry is not None:
                    self.last_generate_telemetry["total_attempts"] += 1
                    if attempt > 1:
                        self.last_generate_telemetry["retries"] += 1
                response = (
                    self.client.models.generate_content(
                        model=self.model,
                        contents=contents,
                        config=types.GenerateContentConfig(
                            response_mime_type=(
                                "application/json"
                            ),
                            response_schema=(
                                response_schema
                            ),
                            temperature=(
                                self.temperature
                            ),
                            seed=int(seed),
                        ),
                    )
                )

                break

            except errors.APIError as exc:
                status_code = getattr(
                    exc,
                    "code",
                    None,
                )

                if (self.last_generate_telemetry is not None
                        and status_code in TRANSIENT_STATUS_CODES):
                    self.last_generate_telemetry["retryable_errors"].append({
                        "type": type(exc).__name__, "status_code": int(status_code)})

                if (
                    status_code
                    not in TRANSIENT_STATUS_CODES
                    or attempt
                    >= self.api_max_attempts
                ):
                    raise

                delay_s = (
                    self.api_retry_seconds
                    * (
                        2 ** (
                            attempt - 1
                        )
                    )
                )

                if self.last_generate_telemetry is not None:
                    self.last_generate_telemetry["backoff_seconds"].append(delay_s)
                self.sleep_fn(
                    delay_s
                )

        if response is None:
            raise RuntimeError(
                "Gemini did not return a response."
            )

        parsed = getattr(
            response,
            "parsed",
            None,
        )

        if parsed is not None:
            if hasattr(
                parsed,
                "model_dump",
            ):
                return parsed.model_dump()

            return parsed

        text = getattr(
            response,
            "text",
            None,
        )

        if not text:
            raise RuntimeError(
                "Gemini returned neither parsed data nor text."
            )

        return json.loads(
            text
        )
