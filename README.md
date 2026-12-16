# StackelbergPlanningHeuristicStudy

This repository accompanies the paper **Exploring Heuristic Search in Stackelberg Planning**.

## 1. Planner

### 1.1. Implementation

The experiments are based on the SLS planner introduced by Torralba et al. (2021) in *Faster Stackelberg Planning via Symbolic Search and Information Sharing*.

- [Original paper](https://doi.org/10.1609/icaps.v35i13.17425)
- [Original implementation and benchmarks](https://doi.org/10.5281/zenodo.4320574)

We made some minor changes to the code to be able to use the merge-and-shrink heuristic. The code can be found in the sls_planner folder.

### 1.2. Benchmarks

The experiments use a subset of the NEW benchmark collection provided by Torralba et al. (2021). The exact benchmark we used is the *benchmark.zip* file.

### 1.3. Heuristic configurations

The following heuristic configurations are evaluated:

| Configuration | Heuristic | Admissible |
|---|---|---|
| `deadcut` | Maximum of LM-cut and dead-end PDB | Yes |
| `deadpdb` | Dead-end pattern databases | Yes |
| `max` | Maximum heuristic | Yes |
| `ipdb` | Incremental pattern databases | Yes |
| `lmcut` | LM-cut | Yes |
| `mas` | Merge-and-Shrink | Yes |
| `add` | Additive heuristic | No |
| `cea` | Context-enhanced additive heuristic | No |
| `cg` | Causal graph heuristic | No |
| `ff` | FF heuristic | No |
| `goalcount` | Goal-counting heuristic | No |

Additionally, blind search and symbolic search are evaluated as baselines.

### 1.4. Experimental setup

All experiments were conducted on the [sciCORE HPC cluster](https://scicore.unibas.ch/) at the University of Basel.

The following resource limits were applied to each run:

- Time limit: 1800 seconds (30 minutes)
- Memory limit: 8 GB

### 1.5. Requirements

In order to build and run the planner the following are necessary:
- Python 3.12
- Python Packages: matplotlib numpy scipy

To install the packages run this command:
```bash
python3.12 -m pip install matplotlib numpy scipy
```

### 1.5. Building the planner

```bash
./build_all
```

### 1.6. Running the experiments

We used three different configurations depending on the type of heuristic used or if it is the symbolic search variant.

For admissible heuristics:
```bash
./sls_planner/fast-downward.py \
    --overall-memory-limit 8000M \
    --overall-time-limit 30m \
    <domain_file.pddl> \
    <problem_file.pddl> \
    --heuristic "h=<heuristic>"
    --search "sym_stackelberg(optimal_engine=explicit(search_engine=astar(h), is_optimal_solver=true, plan_reuse_upper_bound=false), upper_bound_pruning=false)"
```

For inadmissible heuristics:
```bash
./sls_planner/fast-downward.py \
    --overall-memory-limit 8000M \
    --overall-time-limit 30m \
    <domain_file.pddl> \
    <problem_file.pddl> \
    --heuristic "h=<heuristic>"
    --search "sym_stackelberg(optimal_engine=explicit(search_engine=astar(h), is_optimal_solver=false, plan_reuse_upper_bound=false), upper_bound_pruning=false)"
```

For symbolic search:
```bash
./sls_planner/fast-downward.py \
    --overall-memory-limit 8000M \
    --overall-time-limit 30m \
    <domain_file.pddl> \
    <problem_file.pddl> \
    --heuristic "h=<heuristic>"
    --search "sym_stackelberg(optimal_engine=symbolic(plan_reuse_minimal_task_upper_bound=false, plan_reuse_upper_bound=false), upper_bound_pruning=false)"
```

## 2. Plotting

This section describes how the experimental results are processed and how the tables and figures presented in the paper are generated.

### 2.1. Extracting results as CSV

First we extract all the results as a CSV file to make processing easier later. To do this run the script:
```bash
python3 scripts/extract_heuristic_results_csv.py
```

### 2.2 Plotting

To create the plots used in the paper run this command:

```bash
python3 scripts/plot_overall_resources_by_coverage.py --input heuristic-results.csv --output-dir overall-resource-plots-by-coverage
```

For the runtime plot we used the "--linear" flag.

