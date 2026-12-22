import unittest
from types import SimpleNamespace
from unittest.mock import patch

from pydantic import BaseModel

from thesis.llm.gemini_structured_generator import (
    GeminiStructuredGenerator,
)


class DummyResponseSchema(
    BaseModel
):
    value: int


class FakeModels:
    def __init__(
        self,
        responses,
    ):
        self.responses = list(
            responses
        )

        self.calls = []

    def generate_content(
        self,
        *,
        model,
        contents,
        config,
    ):
        self.calls.append(
            {
                "model": model,
                "contents": contents,
                "config": config,
            }
        )

        response = self.responses.pop(
            0
        )

        if isinstance(
            response,
            Exception,
        ):
            raise response

        return response


class FakeClient:
    def __init__(
        self,
        responses,
    ):
        self.models = FakeModels(
            responses
        )


class TestGeminiStructuredGenerator(
    unittest.TestCase
):
    def test_uses_requested_model_prompt_schema_and_seed(
        self
    ):
        client = FakeClient(
            [
                SimpleNamespace(
                    parsed={
                        "value": 7,
                    },
                    text=None,
                ),
            ]
        )

        generator = (
            GeminiStructuredGenerator(
                model="test-model",
                temperature=0.8,
                client=client,
            )
        )

        result = generator.generate(
            prompt="test prompt",
            response_schema=(
                DummyResponseSchema
            ),
            seed=123,
        )

        self.assertEqual(
            result,
            {
                "value": 7,
            },
        )

        call = client.models.calls[
            0
        ]

        self.assertEqual(
            call["model"],
            "test-model",
        )

        self.assertEqual(
            call["contents"],
            "test prompt",
        )

        self.assertEqual(
            call["config"].seed,
            123,
        )

        self.assertEqual(
            call[
                "config"
            ].temperature,
            0.8,
        )

        self.assertEqual(
            call[
                "config"
            ].response_mime_type,
            "application/json",
        )

    def test_parsed_pydantic_response_is_converted_to_dict(
        self
    ):
        client = FakeClient(
            [
                SimpleNamespace(
                    parsed=DummyResponseSchema(
                        value=9
                    ),
                    text=None,
                ),
            ]
        )

        generator = (
            GeminiStructuredGenerator(
                model="test-model",
                temperature=0.8,
                client=client,
            )
        )

        result = generator.generate(
            prompt="test",
            response_schema=(
                DummyResponseSchema
            ),
            seed=1,
        )

        self.assertEqual(
            result,
            {
                "value": 9,
            },
        )

    def test_text_json_is_used_as_fallback(
        self
    ):
        client = FakeClient(
            [
                SimpleNamespace(
                    parsed=None,
                    text='{"value": 11}',
                ),
            ]
        )

        generator = (
            GeminiStructuredGenerator(
                model="test-model",
                temperature=0.8,
                client=client,
            )
        )

        result = generator.generate(
            prompt="test",
            response_schema=(
                DummyResponseSchema
            ),
            seed=1,
        )

        self.assertEqual(
            result,
            {
                "value": 11,
            },
        )

    def test_empty_response_is_rejected(
        self
    ):
        client = FakeClient(
            [
                SimpleNamespace(
                    parsed=None,
                    text=None,
                ),
            ]
        )

        generator = (
            GeminiStructuredGenerator(
                model="test-model",
                temperature=0.8,
                client=client,
            )
        )

        with self.assertRaises(
            RuntimeError
        ):
            generator.generate(
                prompt="test",
                response_schema=(
                    DummyResponseSchema
                ),
                seed=1,
            )

    def test_invalid_attempt_count_is_rejected(
        self
    ):
        with self.assertRaises(
            ValueError
        ):
            GeminiStructuredGenerator(
                model="test-model",
                temperature=0.8,
                api_max_attempts=0,
                client=FakeClient([]),
            )

    def test_negative_retry_delay_is_rejected(
        self
    ):
        with self.assertRaises(
            ValueError
        ):
            GeminiStructuredGenerator(
                model="test-model",
                temperature=0.8,
                api_retry_seconds=-1.0,
                client=FakeClient([]),
            )


    def test_safe_telemetry_immediate_success_retry_and_final_failure(self):
        import json
        from google.genai.errors import ServerError
        from thesis.llm.image_attachment import ImageAttachment

        sensitive = "secret-key prompt response candidate base64 signed-url error-body"
        for failures, max_attempts, success in ((0, 4, True), (1, 4, True), (4, 4, False)):
            with self.subTest(failures=failures):
                errors = [ServerError(503, {"error": {"message": sensitive}})
                          for _ in range(failures)]
                responses = errors + ([SimpleNamespace(parsed={"value": 7})] if success else [])
                client = FakeClient(responses)
                delays = []
                clock = iter([10.0, 609.715])
                generator = GeminiStructuredGenerator(
                    model="test-model", temperature=0.8, api_key=sensitive,
                    api_max_attempts=max_attempts, api_retry_seconds=2.0,
                    client=client, sleep_fn=delays.append,
                    telemetry_enabled=True, clock_fn=lambda: next(clock))
                attachment = ImageAttachment(b"\x89PNG\r\n\x1a\nsensitive-png")
                kwargs = dict(prompt=sensitive, response_schema=DummyResponseSchema,
                              seed=7, attachment=attachment)
                if success:
                    self.assertEqual(generator.generate(**kwargs), {"value": 7})
                else:
                    with self.assertRaises(ServerError) as raised:
                        generator.generate(**kwargs)
                    self.assertIs(raised.exception, errors[-1])
                attempts = failures + int(success)
                expected_delays = [2.0 * 2 ** i for i in range(attempts - 1)]
                telemetry = generator.last_generate_telemetry
                self.assertEqual(telemetry, {
                    "elapsed_wall_time_s": 599.715,
                    "total_attempts": attempts, "retries": attempts - 1,
                    "backoff_seconds": expected_delays,
                    "retryable_errors": [{"type": "ServerError", "status_code": 503}] * failures,
                    "outcome": "success" if success else "failure"})
                self.assertEqual(delays, expected_delays)
                self.assertNotIn(sensitive, json.dumps(telemetry, allow_nan=False))
                self.assertEqual(len(client.models.calls), attempts)
                contents = client.models.calls[0]["contents"]
                for call in client.models.calls:
                    self.assertIs(call["contents"], contents)
                    self.assertEqual(call["config"].seed, 7)
                    self.assertIs(call["config"].response_schema, DummyResponseSchema)
                self.assertEqual(contents[0], sensitive)
                self.assertEqual(contents[1].inline_data.data, attachment.data)

    def test_telemetry_resets_between_calls_and_parse_failure_is_failure(self):
        client = FakeClient([SimpleNamespace(parsed={"value": 7}),
                             SimpleNamespace(parsed=None, text="invalid json")])
        clock = iter([0.0, 1.0, 2.0, 5.0])
        generator = GeminiStructuredGenerator(
            model="test", temperature=0.8, client=client, telemetry_enabled=True,
            clock_fn=lambda: next(clock))
        kwargs = dict(prompt="test", response_schema=DummyResponseSchema, seed=1)
        generator.generate(**kwargs)
        first = generator.last_generate_telemetry
        with self.assertRaises(ValueError):
            generator.generate(**kwargs)
        self.assertEqual(first["outcome"], "success")
        self.assertEqual(generator.last_generate_telemetry["outcome"], "failure")
        self.assertEqual(generator.last_generate_telemetry["total_attempts"], 1)
        self.assertEqual(generator.last_generate_telemetry["elapsed_wall_time_s"], 3.0)

    def test_disabled_telemetry_does_not_read_clock(self):
        def forbidden():
            raise AssertionError("Disabled telemetry must not read the clock")
        generator = GeminiStructuredGenerator(
            model="test", temperature=0.8,
            client=FakeClient([SimpleNamespace(parsed={"value": 7})]), clock_fn=forbidden)
        self.assertEqual(generator.generate(prompt="test", response_schema=DummyResponseSchema,
                                            seed=1), {"value": 7})
        self.assertIsNone(generator.last_generate_telemetry)

    def test_nonretryable_error_does_not_sleep(self):
        from google.genai.errors import ClientError
        failure = ClientError(400, {"error": {"message": "sensitive"}})
        delays = []
        generator = GeminiStructuredGenerator(
            model="test", temperature=0.8, client=FakeClient([failure]),
            sleep_fn=delays.append, telemetry_enabled=True)
        with self.assertRaises(ClientError) as raised:
            generator.generate(prompt="test", response_schema=DummyResponseSchema, seed=1)
        self.assertIs(raised.exception, failure)
        self.assertEqual(delays, [])
        self.assertEqual(generator.last_generate_telemetry["retryable_errors"], [])
        self.assertEqual(generator.last_generate_telemetry["total_attempts"], 1)
        self.assertEqual(generator.last_generate_telemetry["outcome"], "failure")

    def test_interrupted_backoff_does_not_count_an_unstarted_retry(self):
        from google.genai.errors import ServerError
        def interrupt(delay):
            raise KeyboardInterrupt()
        generator = GeminiStructuredGenerator(
            model="test", temperature=0.8,
            client=FakeClient([ServerError(503, {"error": {"message": "secret"}})]),
            sleep_fn=interrupt, telemetry_enabled=True)
        with self.assertRaises(KeyboardInterrupt):
            generator.generate(prompt="test", response_schema=DummyResponseSchema, seed=1)
        self.assertEqual(generator.last_generate_telemetry["total_attempts"], 1)
        self.assertEqual(generator.last_generate_telemetry["retries"], 0)
        self.assertEqual(generator.last_generate_telemetry["backoff_seconds"], [2.0])
        self.assertEqual(generator.last_generate_telemetry["outcome"], "failure")


if __name__ == "__main__":
    unittest.main()