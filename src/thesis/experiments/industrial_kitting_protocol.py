from copy import deepcopy


PILOT_PROTOCOL_NAME = "pilot_v1"

PILOT_PROTOCOL = {
    "name": PILOT_PROTOCOL_NAME,
    "budget": 30,
    "methods": {
        "random": {},
        "ga": {
            "population_size": 10,
            "tournament_size": 3,
            "mutation_probability": 0.30,
            "mutation_fraction": 0.10,
        },
        "vlm": {
            "mode": "baseline",
            "model": "gemini-3.1-flash-lite",
            "temperature": 0.8,
            "batch_size": 6,
            "top_k": 2,
            "max_failed": 3,
            "api_max_attempts": 5,
            "api_retry_seconds": 15.0,
        },
    },
}


FINAL_PROTOCOL_NAME = "final_v1"
FINAL_PROTOCOL = deepcopy(PILOT_PROTOCOL)
FINAL_PROTOCOL.update(name=FINAL_PROTOCOL_NAME, budget=100)


# Additive preparation only: no final budget, seed set or repetitions assigned.
from thesis.experiments.industrial_kitting_v2 import PROTOCOL_NAME as V2_PROTOCOL_NAME

VISUAL_RCP_V2_PROTOCOL = {
    "name": V2_PROTOCOL_NAME,
    "budget": None,
    "methods": {"vlm": deepcopy(PILOT_PROTOCOL["methods"]["vlm"])},
}
VISUAL_RCP_V2_PROTOCOL["methods"]["vlm"].update(
    campaign=V2_PROTOCOL_NAME,
    visual_context="pybullet_composite_clean_v3",
)

PROTOCOLS = {
    V2_PROTOCOL_NAME: VISUAL_RCP_V2_PROTOCOL,
    PILOT_PROTOCOL_NAME: PILOT_PROTOCOL,
    FINAL_PROTOCOL_NAME: FINAL_PROTOCOL,
}


def supported_protocols():
    return tuple(
        sorted(
            PROTOCOLS.keys()
        )
    )


def get_protocol(
    name,
):
    name = str(
        name
    ).strip().lower()

    if name not in PROTOCOLS:
        raise ValueError(
            f"Unsupported protocol {name!r}. "
            f"Supported protocols: {supported_protocols()}"
        )

    return deepcopy(
        PROTOCOLS[
            name
        ]
    )


def get_method_config(
    protocol,
    method,
):
    method = str(
        method
    ).strip().lower()

    methods = protocol[
        "methods"
    ]

    if method not in methods:
        raise ValueError(
            f"Method {method!r} is not defined "
            f"in protocol {protocol['name']!r}."
        )

    return deepcopy(
        methods[
            method
        ]
    )
