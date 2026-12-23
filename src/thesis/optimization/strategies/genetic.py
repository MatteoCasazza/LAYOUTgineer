import copy
import random


def _validate_config(
    *,
    budget,
    population_size,
    tournament_size,
    mutation_probability,
    mutation_fraction,
):
    budget = int(budget)
    population_size = int(population_size)
    tournament_size = int(tournament_size)

    mutation_probability = float(
        mutation_probability
    )
    mutation_fraction = float(
        mutation_fraction
    )

    if budget <= 0:
        raise ValueError(
            "budget must be positive."
        )

    if population_size <= 0:
        raise ValueError(
            "population_size must be positive."
        )

    if population_size > budget:
        raise ValueError(
            "population_size cannot exceed budget."
        )

    if tournament_size <= 0:
        raise ValueError(
            "tournament_size must be positive."
        )

    if not (
        0.0
        <= mutation_probability
        <= 1.0
    ):
        raise ValueError(
            "mutation_probability must be in [0, 1]."
        )

    if mutation_fraction < 0.0:
        raise ValueError(
            "mutation_fraction must be non-negative."
        )

    return {
        "budget": budget,
        "population_size": population_size,
        "tournament_size": tournament_size,
        "mutation_probability": (
            mutation_probability
        ),
        "mutation_fraction": (
            mutation_fraction
        ),
    }


def _feasible_individuals(
    population,
):
    return [
        individual
        for individual in population
        if individual[
            "objective"
        ] is not None
    ]


def _choose_parent(
    population,
    rng,
    tournament_size,
):
    feasible = (
        _feasible_individuals(
            population
        )
    )

    source = (
        feasible
        if feasible
        else population
    )

    if not source:
        raise RuntimeError(
            "Cannot select a parent from "
            "an empty population."
        )

    k = min(
        tournament_size,
        len(source),
    )

    contestants = rng.sample(
        source,
        k,
    )

    if feasible:
        return min(
            contestants,
            key=lambda individual: float(
                individual[
                    "objective"
                ]
            ),
        )

    return rng.choice(
        contestants
    )


def _make_child(
    problem,
    population,
    rng,
    *,
    tournament_size,
    mutation_probability,
    mutation_fraction,
):
    feasible = (
        _feasible_individuals(
            population
        )
    )

    parent_a = _choose_parent(
        population,
        rng,
        tournament_size,
    )

    if len(feasible) >= 2:
        parent_b = _choose_parent(
            population,
            rng,
            tournament_size,
        )

        candidate = (
            problem.search_space.crossover(
                parent_a["candidate"],
                parent_b["candidate"],
                rng,
            )
        )
    else:
        candidate = copy.deepcopy(
            parent_a[
                "candidate"
            ]
        )

    return problem.search_space.mutate(
        candidate,
        rng,
        mutation_probability=(
            mutation_probability
        ),
        mutation_fraction=(
            mutation_fraction
        ),
    )


def run_genetic_search(
    problem,
    *,
    budget,
    seed,
    population_size,
    tournament_size,
    mutation_probability,
    mutation_fraction,
    on_evaluation=None,
):
    """
    Generic generational genetic-search minimizer.

    Required problem interface:
        problem.sample_candidate(rng)
        problem.evaluate(candidate)
        problem.objective_value(evaluation)
        problem.search_space.crossover(...)
        problem.search_space.mutate(...)

    Budget semantics:
        Every call to problem.evaluate() consumes one evaluation,
        including infeasible candidates.

    Selection semantics:
        - if feasible individuals exist, parents are selected only
          among feasible individuals by tournament selection;
        - if none are feasible, parents are sampled from the current
          population;
        - crossover is used when at least two feasible individuals
          exist;
        - otherwise mutation starts from one selected parent.

    There is no forced elitism. Global best is retained only for
    reporting.
    """

    config = _validate_config(
        budget=budget,
        population_size=population_size,
        tournament_size=tournament_size,
        mutation_probability=(
            mutation_probability
        ),
        mutation_fraction=(
            mutation_fraction
        ),
    )

    budget = config[
        "budget"
    ]
    population_size = config[
        "population_size"
    ]
    tournament_size = config[
        "tournament_size"
    ]
    mutation_probability = config[
        "mutation_probability"
    ]
    mutation_fraction = config[
        "mutation_fraction"
    ]

    if not hasattr(
        problem,
        "search_space",
    ):
        raise TypeError(
            "Genetic search requires "
            "problem.search_space."
        )

    rng = random.Random(
        int(seed)
    )

    records = []

    best_candidate = None
    best_evaluation = None
    best_objective = None
    best_evaluation_index = None

    evaluation_index = 0
    generation = 0

    def evaluate_candidate(
        candidate,
        *,
        phase,
        generation_number,
    ):
        nonlocal evaluation_index
        nonlocal best_candidate
        nonlocal best_evaluation
        nonlocal best_objective
        nonlocal best_evaluation_index

        evaluation_index += 1

        evaluation = problem.evaluate(
            candidate
        )

        objective = problem.objective_value(
            evaluation
        )

        if objective is not None:
            objective = float(
                objective
            )

            if (
                best_objective is None
                or objective
                < best_objective
            ):
                best_candidate = (
                    copy.deepcopy(
                        candidate
                    )
                )
                best_evaluation = (
                    copy.deepcopy(
                        evaluation
                    )
                )
                best_objective = objective
                best_evaluation_index = (
                    evaluation_index
                )

        individual = {
            "candidate": candidate,
            "evaluation": evaluation,
            "objective": objective,
        }

        record = {
            "evaluation_index": (
                evaluation_index
            ),
            "generation": int(
                generation_number
            ),
            "phase": phase,
            "candidate": candidate,
            "evaluation": evaluation,
            "objective": objective,
            "best_objective_so_far": (
                best_objective
            ),
        }

        records.append(
            record
        )

        if on_evaluation is not None:
            on_evaluation(
                record
            )

        return individual

    population = []

    for _ in range(
        population_size
    ):
        candidate = (
            problem.sample_candidate(
                rng
            )
        )

        individual = evaluate_candidate(
            candidate,
            phase="initial_population",
            generation_number=0,
        )

        population.append(
            individual
        )

    while evaluation_index < budget:
        generation += 1

        remaining_budget = (
            budget
            - evaluation_index
        )

        offspring_count = min(
            population_size,
            remaining_budget,
        )

        offspring = []

        for _ in range(
            offspring_count
        ):
            candidate = _make_child(
                problem,
                population,
                rng,
                tournament_size=(
                    tournament_size
                ),
                mutation_probability=(
                    mutation_probability
                ),
                mutation_fraction=(
                    mutation_fraction
                ),
            )

            individual = (
                evaluate_candidate(
                    candidate,
                    phase="offspring",
                    generation_number=(
                        generation
                    ),
                )
            )

            offspring.append(
                individual
            )

        if offspring_count == (
            population_size
        ):
            population = offspring

        else:
            # The final generation may be partial because the
            # evaluation budget is authoritative. No further parent
            # selection occurs after the budget is exhausted.
            population = offspring

    return {
        "method": "ga",
        "seed": int(seed),
        "budget": budget,
        "records": records,
        "best_candidate": (
            best_candidate
        ),
        "best_evaluation": (
            best_evaluation
        ),
        "best_objective": (
            best_objective
        ),
        "best_evaluation_index": (
            best_evaluation_index
        ),
        "config": {
            "population_size": (
                population_size
            ),
            "tournament_size": (
                tournament_size
            ),
            "mutation_probability": (
                mutation_probability
            ),
            "mutation_fraction": (
                mutation_fraction
            ),
        },
        "completed_generations": (
            generation
        ),
    }
