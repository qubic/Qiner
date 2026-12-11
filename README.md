# Qubic Reference Miner
This Repo contains the reference implementation of the algoritm used in Qubic.

## Licensing

This project is licensed under the **Anti-Military License**—see the `LICENSE` file for details.

### Third-Party Licenses

This project incorporates code from third-party sources which are governed by different licenses. Full compliance information, including the original copyright notices and terms for these dependencies, can be found in the **`NOTICE`** file in the repository root.

## File structure
- score_common.h: shared functions used for scoring (the random2 pool generator).
- Qiner.cpp: Contains the main process logic/functionality. Mainly shows how to communicate with the node and drive the Standalone miner.
- ant/: the ant-colony reference miner - `AntMiner.cpp` (tree search over the bpp9000 scorer, see the "ant colony on bpp9000" algorithm section) and `ant_colony_message.h` (wire structs, mirroring core `src/network_messages/ant_colony_message.h`).
- K12AndKeyUtill.h, keyUtils.h, keyUtils.cpp: Provide K12 and key conversion utilities/functions.

The algorithm-specific files (the scorer and its task format) are listed in the algorithm section.

# Requirement
- CPU: support at least AVX2 instruction set
- OS: Windows, Linux

# Build
## Windows
### Visual Studio 2022
- Open Qiner.sln
- Build
### Other Visual Studio versions

- Support generation using CMake with below command
```
# Assume in Qiner folder
mkdir build
cd build
"C:\Program Files\CMake\bin\cmake.exe" -G <Visual Studio Generator>
# Example: C:\Program Files\CMake\bin\cmake.exe" -G "Visual Studio 17 2022"
```
- Open Qiner.sln in build folder and build

### Enable AVX512
- Open Qiner.sln
- Right click Qiner->[C/C++]->[Code Generation]->[Enable Enhanced Instruction Set] -> [...AVX512] -> OK

## Linux
Currently support GCC and Clang
- Installed required libraries

For example,
- Ubuntu with GCC
```
sudo apt install build-essential
```
- Ubuntu with Clang
```
sudo apt install build-essential
sudo apt install clang
```


### GCC
Run below command
```
mkdir build
cd build
cmake .. -DCMAKE_BUILD_TYPE=Release
make -j8
```

### Clang
Run below command
```
mkdir build
cd build
CC=clang CXX=clang++ cmake .. -DCMAKE_BUILD_TYPE=Release
make -j8
```

### Enable AVX512
To enable AVX512, -DENABLE_AVX512=1 need to be parse in the cmake command.

Example,
```
# GCC
cmake .. -DCMAKE_BUILD_TYPE=Release -DENABLE_AVX512=1

# Clang
CC=clang CXX=clang++ cmake .. -DCMAKE_BUILD_TYPE=Release -DENABLE_AVX512=1
```

# Run
```
./Qiner <Node IP> <Node Port> <MiningID> <Signing Seed> <Mining Seed> <Number of threads>
```
The active algorithm may take an extra trailing argument - see its section below.

Example: 
```
./Qiner 192.168.1.2 31841 BZBQFLLBNCXEMGLOBHUVFTLUPLVCPQUASSILFABOFFBCADQSSUPNWLZBQEXK aaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaa aaaaaaaaaa
aaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaa 8
```

# Algorithm 2026-08-14 (ant colony on bpp9000)

Standalone bpp9000 mining (`Qiner`) searches from your identity's root network for any network that scores at or below the epoch threshold; every solution stands alone. **Ant-colony mining is tree search over the same scorer.** You take a *parent* network already in the tree - your identity's own root, or a node you placed earlier - inherit its network (start state, wiring, LUTs), mutate one of the three under your nonce, and score the result. A hit must strictly beat its parent's rating, and at shift 0 it must also clear the epoch threshold. On acceptance it becomes a new tree node that can be extended further, so the colony converges toward the network that reaches the furthest frame, breaking ties on the lowest error. A child inherits its parent's shift, so reach ratchets up the tree and never goes backwards.

Trees are **per-identity**: a forest, one tree per mining identity, and you only ever extend your own nodes. `AntMiner.cpp` is the reference implementation; the Standalone `Qiner` is unchanged and still available.

## Live task data (draft)

The task data is no longer a pinned task file. It is built from hourly BTC/USDT prices that the nodes fetch on-chain, and it grows by one hour at a time during the epoch. What this changes for a miner:

- **Task data per anchor tick** - a solution is graded on the targets known before its anchor tick. Ask the node for them (`REQUEST_BPP9000_TASK_DATA`, 80 / 81); the answer also carries the **shift limit**, the last frame a solution with that anchor tick may reach.
- **Parent within the shift limit** - a child whose parent's shift is above the shift limit of the child's anchor tick gets no score.
- **Beat the parent on the same data** - a child of a stored parent must beat that parent rated on the child's task data, not only the parent's recorded rating; otherwise it gets no score and the deposit is kept. A child of the root is exempt.
- **One solution per identity per tick** - of several solution transactions of one identity in the same tick, the node processes only the one at the highest transaction index; the others are skipped and their deposit is returned. A node publishes one queued solution per computor per tick, so `AntMiner` needs no extra gate.

`AntMiner` implements the first three (mining loop, steps 5b and 6). It mines for the epoch it was started in and stops when the node reports another epoch; start it again for the new epoch. Full rules and wire layouts: core `doc/ant_colony_mining.md`, sections 2.3a and 2.7(d). The Standalone `Qiner` sections below describe the standalone program and its task file; the node takes its task data from the price series and counts bpp9000 solutions only through the ant colony.

**Bootstrap file of the first live epoch** (for whoever builds the release): `python3 tools/fetch_btc_prices.py --out btc_prices.csv` writes the last 8929 hourly prices, and `btc_price_bootstrap btc_prices.csv <epoch>` turns them into `btc_price_bootstrap.bin` and prints `BTC_FEED_MIN_HOUR` and `BTC_PRICE_BOOTSTRAP_HASH` for core `src/public_settings.h`. Both print the time range of the prices; `--period-sec` must equal the node's `BTC_FEED_PERIOD_SEC` (3600 on mainnet).

## Prediction phase

During an epoch the ranking switches from training to prediction. Only an accepted solution with at most `threshold` errors in its frame **answers**, and an identity **qualifies** with its first one. The threshold is 8760, the whole frame, so every accepted solution answers. The epoch switches when the first computor has qualified. From then on the network of a qualified identity answers every coming hour with "up" or "down", the node counts the hours it got right, and once it has 50 correct hours the identity is ranked by its accuracy (correct hours / counted hours). If no computor has qualified when 24 hours or less of the epoch are left, the epoch does not switch and every identity is ranked by training. The rules are in core `doc/ant_colony_mining.md`, section 2.4a. What matters for a miner:

- **Answers** - a network's answer for hour `baseHour + 1 + k` is its output at emit `8760 + k`: `0` = down, `1` = up, `2` = none. A network has no inputs, so its answers are fixed when it is created. `collectOutputs()` in `src/score_bpp9000.h` computes them.
- **Which network answers** - before the switch the identity's best solution, after the switch its last accepted one, also a weaker one.
- **Deadline** - a solution answers an hour only if it is executed more than `deadlineSeconds` (3600 s) before that hour: hour 11:00 at 09:59:59.999 at the latest, 10:00:00.000 is too late. A later one answers from the next hour on.
- **Counting** - an hour is counted when its price is stored. An hour without a price is counted for nobody.

Two requests, neither signed (layouts in `src/ant/ant_colony_message.h`):

| Request | Types | Reply |
|---|---|---|
| `REQUEST_PREDICTION_PHASE`, no payload | 82 / 83 | `switchTick` (0 = training), `switchFirstHour`, `computorsQualified`, `threshold`, `deadlineSeconds`, `foldedDigest` (24 bytes) |
| `REQUEST_PREDICTION_IDENTITY`, a 32-byte public key | 84 / 85 | `firstHour` (0 = not qualified), `hours`, `correct`, `solutionTick`, `solutionIndexInTick`, `baseHour`, `answers[168]` (192 bytes) |

`foldedDigest` is a digest of the node's prediction state. Two nodes in sync report the same value; it is 0 in training.

**What `AntMiner` does**

- It computes the answers of every solution before sending it and prints the next three:
  ```
  Submitted: depth 4, score 3498 (parent score 3502), anchor 91688351
    its answers if accepted: hour 2423871 up hour 2423872 down hour 2423873 up
  ```
- It reads both requests with every resolve cycle and prints the phase and the state of its identity:
  ```
  | prediction: training, 0 computors qualified (threshold 8760, deadline 3600 s) | this ID: not qualified |
  | prediction: ranking since tick 91688106, first counted hour 494123, state digest 5f1c22a0 | this ID: 7 correct of 12 counted hours (58.3%, from hour 494123), answering solution 91688342/17, next hour: up |
  ```
- It checks the answers the node holds for its identity against the ones it computes from the same network. A solution replaces only the hours that were still open when it was executed, so the check counts the hours from the last difference on:
  ```
  | answers of solution 91688342/17 computed here: equal to the node's for the 152 hours from hour 494140 on, 2 earlier hours were closed |
  ```
  The line ends in `MISMATCH` when no hour is equal or more than 24 earlier hours differ.
A node without the two requests gives no reply: `AntMiner` waits 20 seconds once at start, prints `no prediction status`, and mines as before.

**Reference prediction strategy: the best network predicts**

The node takes the *last accepted* solution within the threshold as an identity's predicting network, also when that solution is weaker than an earlier one. `AntMiner` therefore changes two things once the epoch has switched and its identity has qualified:

| | In training | While the identity predicts |
|---|---|---|
| Parent of the next walk | the best own node; 1 round in 8 a random own node or the root | the best own node only |
| Which hits are sent | every hit | only a hit that beats the best network; the others are counted as `weak-skipped` |

So every new predictor is rated better than the one before. `AntMiner` does not choose its answers by any other information: the network within the threshold that scores best on the known prices predicts.

In the code this is one block at `Prediction strategy (reference)` in `src/ant/AntMiner.cpp` with two functions: `mayExplore()` decides the parent, `shouldSend()` decides which hits go out. A miner with another strategy changes these two; the answers of a hit are in `MineResult::answers` before it is sent.

## Where the tree lives

The authoritative tree lives on the **node** - it is the consensus store (a per-identity forest), and every accepted solution becomes a node in it. The node also recomputes every claimed score deterministically and gates acceptance, so the miner's real job is to reproduce the node's score bit-exactly and submit on time. Everything the miner keeps locally is advisory; consensus lives on the node.

But the miner does **not** have to treat that tree as remote storage it queries on every step. Extending a parent needs the parent's ANN, and scoring is fully deterministic in `(parentANN, pubkey, nonce, anchorDigest)` - so a miner can **build the tree locally and avoid fetching ANNs**:

- **Your own nodes** - the miner already holds the winning network of every solution it computed, so extending your own frontier needs no fetch. The reference `AntMiner` keeps exactly that (`ownNodes[].ann`) and, since trees are per-identity, only ever extends its own nodes - so its mining loop fetches no ANN at all.
- **A node you did not compute** (a pool splitting one identity across workers, or after a restart) - either ask the node for the parent's ANN, or rebuild it locally by replaying the lineage from the root under the on-chain `(nonce, anchor)` values. Both land on the same ANN; the local rebuild trades CPU for network round-trips. `AntMiner` takes the first route once at startup (step 3b): without it a restarted miner abandons the tree it paid deposits to build and climbs again from the root.

The node still owns what only it can: the epoch context (root seed, threshold, freshness window, child cap), the anchors, acceptance gating, and the deposit refund/forfeit. Full wire and consensus contract: core `doc/ant_colony_mining.md`.

## Build and run

`AntMiner` builds alongside `Qiner` from the same CMake / `Qiner.sln` (target `AntMiner`).

```
./AntMiner <Node IP> <Node Port> <MiningID> <Signing Seed> [Threads] [--operator SEED]
```
There is **no Mining Seed argument** (unlike the Standalone `Qiner`): the pool seed is the epoch spectrum digest, which `AntMiner` reads from the node's epoch context - so it cannot mine a wrong or stale pool by hand. There is **no task file** either: the task data is built from live hourly BTC/USDT prices, and `AntMiner` reads it from the node for every anchor tick (`REQUEST_BPP9000_TASK_DATA`). `--task FILE` is still accepted and ignored.
- **Signing Seed** signs the solution `BROADCAST_MESSAGE`s. Its identity must hold enough QUs for message dissemination (`MESSAGE_DISSEMINATION_THRESHOLD`) and must not be the MiningID itself (the node treats a self-signed message as encrypted).
- **`--operator SEED`** signs the identity-tree queries (`REQUEST_ANT_IDENTITY_TREE`).

Example:
```
./AntMiner 192.168.1.2 31841 BZBQ...WLZBQEXK aaaa...aaa 8 --operator bbbb...bbb
```

## The mining loop

What `AntMiner` does each round:

1. **Epoch context** (`REQUEST_ANT_EPOCH_CONTEXT`) - spectrum digest (seeds the `random2` pool), the data hash of the epoch's task data, threshold, freshness window, per-parent child cap.
2. **No task file** - the task data comes from the node, per anchor tick (step 5b).
3. **Root** - `deriveRootANN(publicKey)` from the pool: this identity's own root network, so every tree starts from a different one. Never stored on-chain; you compute it. The spectrum digest seeds the pool; the public key selects where in it the root material is read.
3b. **Adopt the existing tree** (startup only) - page this identity's tree (`REQUEST_ANT_IDENTITY_TREE`) and fetch each node's stored ANN (`REQUEST_ANT_PARENT_ANN`), adopting the bytes directly, so a restart resumes from the on-chain frontier instead of the root. Nothing is persisted locally; the node is the source of truth. Costs one tree walk plus one ANN fetch per node. A node whose ANN the pool evicted is kept for bookkeeping but never extended, and without `--operator` the query is refused and the miner warns it is restarting from ROOT.
4. **Parent selection** - the best resolved own node (lowest score = deepest frontier), else the root. 1-in-8 rounds explore a random resolved node or the root instead, so the search does not lock into one basin. (Pools tune this policy.)
5. **Anchor first** - pick the latest completed tick (stepping back past ticks the node stored no data for). Its digest `K12(anchorTick \|\| K12(TickData))` is part of the child RNG seed, so the anchor is fixed *before* mining and keeps the hit inside the freshness window.
5b. **Task data of the anchor tick** (`REQUEST_BPP9000_TASK_DATA`) - the node answers with the **shift limit** of that tick and `8760 + shiftLimit` targets (one byte per hour, `0` or `1`). The targets are the hourly BTC/USDT price moves known before the anchor tick; every hour the node stores during the epoch adds one target and raises the shift limit by one (at most 168). The miner checks that the first 8760 targets hash (K12) to `dataHash` of the epoch context, hands the targets to the scorer (`loadTaskTargets`), and does not mine a parent whose shift is above the shift limit - the node gives such a child no score.
6. **Search** - random canonical nonce, `computeScoreFromParent(parentANN, parentShift, pubkey, nonce, anchorDigest, shiftLimit)`; the frame slides no further than `shiftLimit`. The walk first rates the unmutated parent on the same targets (`parentRating`). Keep a hit when the child's rating `(shift, error)` beats `parentRating` (a child of the root has no rating to beat) and clears the frame-0 floor (`shift > 0` or `error <= threshold`). The node applies the same parent test: a child of a stored parent that does not beat the parent rated on the child's task data gets no score, and the deposit is kept.
7. **Submit** - only if the anchor is still inside the freshness window (else drop as stale) and the parent is under its child cap. The cap is checked against the node's own `childCount` from the last tree read plus any submissions it has not caught up with yet - never against a counter local to this process, which a restart would silently reset.

   **Why the miner gates this.** Your `BROADCAST_MESSAGE` is free, but it is half the path: the computor turns an accepted message into an `AntColonyMiningSolutionTransaction` funded with `SOLUTION_SECURITY_DEPOSIT` from its own balance, refunded only on `Valid`/`ValidNotStored` with a matching claimed score. Every reject keeps the deposit. The node pre-filters duplicates and over-cap candidates, but `childCount` only grows, so a parent can reach the cap between publication and execution - a race only the miner can reduce. A miner submitting solutions the node will reject is spending its computor's money. Sent as a `BROADCAST_MESSAGE` whose decrypted `gammingKey[0] == 3` (`MESSAGE_TYPE_ANT_SOLUTION`); payload = parent ref + anchor tick + claimed score + nonce.
8. **Resolve** - every ~10 s, read your own tree back (operator-signed `REQUEST_ANT_IDENTITY_TREE`), learn each submitted node's self-ref (a child can only extend a parent whose ref is known), and read tree growth. A listing entry carries no nonce, so a submission is matched on `(score, anchorTick, depth, parentRef)` and each entry is **claimed** as it binds - otherwise two of your own hits sharing that tuple would both take the same entry. A wrong pick among interchangeable entries is caught by the LUT self-check in step 9. A node still not on-chain after 3 resolve cycles warns of a likely **anchor-digest mismatch** - compare the printed `Anchor tick N digest=` with the node's F3 line.
9. **ANN self-check** - every 60 s, fetch each resolved own node's stored ANN back once (operator-signed `REQUEST_ANT_PARENT_ANN`) and compare it with the local copy; a node is checked only once, so the cost is one fetch per accepted solution. On mismatch the node is excluded from parent selection - children mined from a wrong local ANN would score differently on-chain, wasting work and forfeiting deposits.

**ANN layout note.** The node's ANN bytes are the full exchanged form - wiring, then the start state, then one LUT row per neuron at its absolute index (bpp9000 has no input neurons, so every neuron has a row). This miner stores the ANN the same way, so node ANN bytes compare and copy directly. Full byte map: core `doc/ant_colony_mining.md`, section 2.7(c).

## Canonical ant nonce

`computeScoreFromParent` rejects a non-canonical nonce with `INVALID_SCORE_VALUE` (`0xFFFFFFFF`), and so does the node - a rejected score forfeits the deposit, so the miner canonicalizes every nonce before scoring.

| Byte | Meaning | Range |
|---|---|---|
| `nonce[0]` | algorithm select | `1` (bpp9000) |
| `nonce[1]` bits 0-3 | `L` - changes per mutation step | `[1, 10]` (`MAX_CHANGES_PER_STEP`) |
| `nonce[1]` bits 4-5 | mutation mode: 2 = wiring is the only canonical mode (bits 6-7 = 0) | `2` |
| `nonce[2]` | `K` - explore-phase length (anti-attractor) | any byte value (`<= NUMBER_OF_MUTATIONS`) |
| `nonce[3..31]` | search-path seed | any |

The Standalone `Qiner` uses the same `nonce[1]` layout but forces `K = 0`; the scorer no longer clamps, so both paths require `L`, the mode, and `K` already in range.

## Scorer API - two entry points, one walk

Both entry points feed the same anti-attractor local search (`computeScoreFromCurrent(L, K, mode)`); they differ only in where the starting network and the mutation seeds come from.

| Aspect | Standalone (`Qiner`) | Ant (`AntMiner`) |
|---|---|---|
| Entry | `computeScore(pubkey, nonce)` | `deriveRootANN` + `loadTaskTargets(targets, count)` + `computeScoreFromParent(parentANN, parentShift, pubkey, nonce, anchorDigest, shiftLimit)` |
| Starting network | task wiring + start state/LUTs from `K12(pubkey)` - your root | the parent's network (root or a fetched node) |
| Mutation seeds | `K12(pubkey \|\| nonce[3..31])` | `K12(pubkey \|\| nonce[3..31] \|\| anchorDigest)` - anchor-bound |
| `K` (explore) | forced 0 | `nonce[2]` |
| Pool | owned (`initialize` fills it) | shared read-only (`setPool`), one pool across all threads |

`getBestANN` returns the evolved network of the winning search; it becomes the child node the next depth extends.

# Algorithm 2026-09-21 (bpp9000, rolling frame)

## Files
- score_bpp9000.h: the bpp9000 scorer (an autonomous recurrent ternary-LUT network).
- task_file.h: the unified task-file format (topology + data blocks) with pack/parse and hash helpers.

## Run argument
The miner takes one optional trailing CLI argument - `[Task file path]` - the path to the bpp9000 task file; it defaults to `task_bpp9000.bin`.

## Overview
An autonomous recurrent ternary network. Given a task (a target output sequence), the network runs on its own from a fixed start state and emits an output sequence; mining searches for the network - its start state, wiring, or LUTs - that reproduces the target with the fewest errors. The score is that error count (lower is better). The task is loaded from a unified task file (defaults to `task_bpp9000.bin`).

## Key concepts
- Every value is a **trit** in `{0, 1, 2}`, where `2 = UNKNOWN`.
- The network has `P` neurons; every neuron computes and owns a `27`-entry **LUT** (`3^3`). There are no input neurons.
- A neuron's next value is `LUT[t0 + 3*t1 + 9*t2]`, indexed by its three neighbours' trits.
- Wiring is explicit per neuron (`neighborIndices[n*K + k]`, any neuron in `[0, P)`). One **control neuron** self-clocks the emits: on each step where it is not UNKNOWN, the output neuron is graded against the next target value.
- The network runs continuously from its start state (never reset). A solution is its start state, wiring, and LUTs; one mutation mode - declared in the nonce - changes one of the three.

## Random sources
Where every part of the network comes from. `random2` never invents bytes - it reads them out of the pool, and the "derived from" value only selects the read positions.

| Source | Derived from | When |
|---|---|---|
| `random2` pool | epoch spectrum digest | epoch start |
| Control + output indices | mining seed, shared by every miner | epoch start |
| Root wiring + start state + LUTs (standalone) | `K12(publicKey)` | per public key |
| Root wiring + start state + LUTs (ant root) | `K12(publicKey)` | per identity |
| Mutation seeds | `K12(publicKey \|\| nonce[3..31])` (+ anchor for the ant path) | per nonce |
| Algorithm select | `nonce[0] == 1` -> bpp9000 | per nonce |
| L (changes per step) | `nonce[1]` bits 0-3 | per nonce |
| Mutation mode | `nonce[1]` bits 4-5 | per nonce |
| K (anti-attractor length) | `nonce[2]` | per nonce |

The random pool is built from the epoch spectrum digest, in Qiner it is seen as miningSeed; the public key decides the standalone root start state and LUTs, the public key and nonce decide *where each draw reads from it*. Control/output placement comes from the mining seed and is the same for every miner in the epoch. Wiring is derived per identity alongside the start state and LUTs, and is one of the three things a nonce may mutate.

## Constants
```
K = NUMBER_OF_NEIGHBORS        // 3, hardcoded (LUT index is base-3 over 3 trits)
P = POPULATION_THRESHOLD       // total neurons, power of 2
T = SEQUENCE_LENGTH            // target values in the task
W = WINDOW_WIDTH               // graded frame width; one score() grades exactly W emits
numberOfWindows = T - W        // data room the frame may slide within
maxTicks = MAX_NUMBER_OF_TICKS // rollout tick budget; exceeding it fails the network
S = NUMBER_OF_MUTATIONS        // search steps

advanceThreshold = ADVANCE_THRESHOLD  // frame error at or below this advances shift by 1; must equal the node's
                                      // BPP9000_ADVANCE_THRESHOLD (default in score_bpp9000.h, build option
                                      // QINER_BPP9000_ADVANCE_THRESHOLD)
shiftCap         = 24 * 7      // highest frame the miner may reach; production predicts one week ahead
SOLUTION_THRESHOLD                 // frame-0 floor, applies only at shift 0; the node sends the epoch's value in
                                   // its epoch context
```

## Rating
A solution is judged by a pair, not a single number.
```
Rating { error, shift }
  error  wrong emits inside the graded frame, lower is better
  shift  rolling-frame position reached, higher is better

isBetterThan(other)     higher shift wins; equal shift is settled by fewer errors
isNotWorseThan(other)   not(other.isBetterThan(this))  // at least as good
errorWorseOrEqual(other) error >= other.error          // the anti-attractor's test, error only
clearsFloor(t)          (shift > 0) || (error <= t)    // the floor only bites at shift 0
```

## Code flow (pseudocode)
```
initialize(miningSeed, taskFile):
    generateRandom2Pool(miningSeed) -> pool
    loadTaskData(taskFile):
        parse + hash-verify the topology block (control + output indices + neighbour wiring)
        parse + hash-verify the data block; keep the output column as the target sequence

// The miner tries random canonical nonces until one solves:
findSolution(publicKey, nonce):
    rating = computeScore(publicKey, nonce)
    return rating.isValid() and rating.clearsFloor(SOLUTION_THRESHOLD)

computeScore(publicKey, nonce):             // standalone: root from the pubkey, K = 0
    L    = nonce[1] bits 0-3                 // changes applied per step
    mode = nonce[1] bits 4-5                 // 1 = start state, 2 = wiring, 3 = LUTs
    deriveRootMaterial(publicKey)           // root wiring + start state + LUTs from the pool
    deriveMutationSeeds(publicKey, nonce)   // the search path (nonce[0..2] excluded)
    shift = 0                               // standalone has no parent, so start at the first frame
    return computeScoreFromCurrent(L, K = 0, mode)
    // Ant path: computeScoreFromParent inherits the parent network AND its shift, and uses K = nonce[2].

advanceShift():                             // slide the frame as far as this fixed network can hold
    loop forever:
        frameError = score()
        if frameError > advanceThreshold: return Rating{ frameError, shift }   // cannot master this frame
        if shift == shiftCap:             return Rating{ frameError, shift }   // the cap
        shift++

computeScoreFromCurrent(L, K, mode):        // K explore steps, then exploit; result is best-ever
    cur  = advanceShift()
    best = cur; snapshotBest()
    for s in 0 .. S-1:
        save the current network and shift
        for i in 0 .. L-1:                              // apply L changes this step
            mutate(mode, mutationSeed[s * MAX_L + i])   // one change of the declared mode
        r = advanceShift()                              // a timed-out rollout is never accepted

        if s < K:                                       // anti-attractor: keep-if-not-better
            if r.isValid() and r.errorWorseOrEqual(cur): cur = r
            else: restore the saved network and shift
            // records nothing: explore never lowers the error
        else:                                           // keep-if-not-worse
            if r.isValid() and r.isNotWorseThan(cur): cur = r
            else: restore the saved network and shift
            if cur.isValid() and cur.isNotWorseThan(best): best = cur; snapshotBest()

    shift = best.shift
    return best        // getBestANN() returns the network snapshotted alongside it

score():                                    // autonomous rollout, self-clocked; lower is better
    set every neuron to its start-state trit
    failures = 0; counter = 0
    loop until counter == shift + W:        // emits shift + W, grades only [shift, shift + W)
        if ticks exceed maxTicks: return INFINITE_ERROR    // fails the whole network
        step every neuron: next = LUT[t0 + 3*t1 + 9*t2] from its three neighbours
        if the control neuron is not UNKNOWN:
            if counter >= shift and output neuron != target[counter]: failures++
            counter++
    return failures

mutate(mode, seed):                         // one change of the declared mode
    mode 1: flip one neuron's start-state trit
    mode 2: rewire one link to a different neuron
    mode 3: flip one LUT entry of one neuron
```

## Task file
Three parts: `[ header ][ topology block ][ data block ]`.

- **Header** - dimensions plus a hash of each block; lets the miner confirm it loaded the intended task.
- **Topology block** - present in the format but **not loaded** (`BPP9000_TASK_HAS_TOPOLOGY 0`): wiring is derived per identity and control/output come from the mining seed. It is skipped by the size its own header declares, so a task written at any population still loads, and its hash is not checked.
- **Data block** - the target sequence: the scorer keeps the output column of each row and grades the network's emits against it (the input column is ignored).

Both blocks are KangarooTwelve-hashed against the header and rejected on mismatch. Byte-level layout is in `task_file.h`.

# Previous algorithms (history)

The algorithms below are retired - their code has been removed from the miner. They are kept here for historical reference.

# Algorithm 2025-05-15 (hyperidentity)

## Definitions and precondition
- The `random2` generator will be used consistently across the entire pipeline.
- Each neuron can hold a value of `-1`, `0`, or `1`.
- Synapse weights range within the continuous interval \([-1, 1]\).
- Every neuron has exactly `2M` **outgoing** synapses. Synapses with zero weight represent *no connection*.
- A synapse is considered to be **owned** by the neuron from which it originates.
- A **mining seed** is used to initialize the random values of both input and output neurons.
- The **nonce** and **public key** determine:
  - The random placement of input and output neurons on a ring,
  - The weights of synapses,
  - The method for selecting synapses during the **evolution** step.
- Symbols,
  - S: evolution step
  - P: max neurons population
  - R: the number of mismatch between expected output and computed ouput
## I. ANN Structure Initialization

Given `nonce` and `pubkey` as seeds, and constants `K`, `L`, `N`, `2M`:

1. Initialize `K + L` neurons arranged in a ring structure.
   - `K` input neurons and `L` output neurons are placed at random positions on the ring.
2. Initialize input and output neuron values randomly.
3. Initialize weights of `2M` synapses with random values in the range `[-1, 1]` (i.e., `-1`, `0`, or `1`).
4. Convert neuron values to **trits**:
   - Keep `1` as is.
   - Change `0` to `-1`.
   - This step occurs **only once**.
5. Run initial tick simulation to initialize the `R` value.

---

## II. Tick Simulation

1. For each neuron, compute the new value as: `new_value = sum(weight × connected_neuron_value)`
2. Clamp each neuron's value to the range `[-1, 1]`.
3. Stop the tick simulation if **any** of the following conditions are met:
- All output neurons have non-zero values.
- `N` ticks have passed.
- No neuron values change.

---

## III. Evolution and Simulation

1. Compute the initial `R_best` — the number of non-matching output bits.
2. Repeat the following mutation steps up to `S` times:
    - Randomly pick a synapse and change its weight:
      - Increase or decrease it by `1` (i.e., ±1).
      - If the new weight is within `[-1, 1]`, proceed.
      - If the new weight becomes `-2` or `2`:
        - Revert the weight to its original value.
        - Insert a **new neuron** immediately after the connected neuron.
        - The new neuron:
          - Copies all **incoming** synapses from the original neuron.
          - Copies only the **mutated** outgoing synapse; all others are set to `0`.
        - Remove any synapses exceeding the `2M` limit per neuron.
3. Remove any neurons (except input/output) that:
    - Have all zero **incoming** synapses, or
    - Have all zero **outgoing** synapses.
4. Stop the evolution if the number of neurons reaches the population limit `P`.
5. Run **Tick Simulation** again.
6. Compute the new `R` value:
    - If `R > R_best`, discard the mutation.
    - If `R ≤ R_best`, accept the mutation and update `R_best = R`.

# Algorithm 2025-12-10 (addition)

## Overview
Focused on implementing an Addition function. The core changes involve the training data set size, input/output representation, and the scoring mechanism.

## Key Changes from Original Algorithm

| Aspect | Original | New |
| -----  | -------- |-----|
| Input neurons | Random, value can be changed in tick simulation | Load from training data, value unchanged in tick simulation|
| Tick simulation | Run once per inference | Run 2^Input pairs|
| Score | Matching bits for 1 pattern | Total matching bits across ALL training pairs|
| Neighbor count | Fixed (always maxNeighbors) | Dynamic (min(maxNeighbors, population-1))|

## Pseudo code
```
// ========== CONSTANTS ==========
// Can be adjusted
K = NUMBER_OF_INPUT_NEURONS      // 14 (7 bits for A + 7 bits for B)
L = NUMBER_OF_OUTPUT_NEURONS     // 8 (8 bits for result C)
N = NUMBER_OF_TICKS              // 120
M = MAX_NEIGHBOR_NEURONS / 2     // 364 (half of 728)
S = NUMBER_OF_MUTATIONS          // 100
P = POPULATION_THRESHOLD         // K + L + S = 122

TRAINING_SET_SIZE = 2^K          // 16,384
MAX_SCORE = TRAINING_SET_SIZE × L  // 131,072
SOLUTION_THRESHOLD = MAX_SCORE × 4/5  // 104,857

// ========== I. NEW DATA STRUCTURES ==========
STRUCT Pair:
    char input[K]                // K/2 bits of A, K/2 bits of B (values: -1 or +1)
    char output[L]               // L bits of C (values: -1 or +1)

Pair allPairs[ALL_PAIRS_SIZE]    // All possible (A, B, C) combinations
Pair selected[SELECTED_SIZE]     // Randomly selected training pairs

// ========== II. INITIALIZATION ==========
FUNCTION initialize(publicKey, nonce):
    // 1. Generate random2 pool
    hash = KangarooTwelve(publicKey || nonce)
    initValue = Random2(hash)

    // 2. Generate all 2^K possible (A, B, C) pairs
    boundValue = 2^(K/2) / 2     // 64 for 7-bit signed [-64, 63]
    index = 0
    FOR A = -boundValue TO boundValue-1:
        FOR B = -boundValue TO boundValue-1:
            C = A + B            // C in range [-128, 126]
            allPairs[index].input[0..K/2-1] = toTernaryBits(A, K/2)   // 7 bits
            allPairs[index].input[K/2..K-1] = toTernaryBits(B, K/2)   // 7 bits
            allPairs[index].output = toTernaryBits(C, L)              // 8 bits
            index++
    
    // 3. Initialize ANN structure
    population = K + L
    // Randomize location of input neurons and output neurons
    randomizeNeuronTypes(initValue)  // K inputs, L outputs
    // Random weights of synapses
    initializeSynapseWeights(initValue)

    // 4. Fist inference for init best score
    inferANN()

// ========== III. SCORING ==========
FUNCTION inferANN():
    totalScore = 0

    // Evaluate ANN on all 2^K pairs
    FOR i = 0 TO ALL_PAIRS-1:
        // Load input values (these stay CONSTANT during ticks)
        setInputNeurons(selected[i].input)

        // Reset output neurons to 0
        resetOutputNeurons()

        // Run tick simulation
        runTickSimulation()

        // Count matching output bits
        FOR j = 0 TO L-1:
            IF outputNeuron[j].value == selected[i].output[j]:
                totalScore++

    RETURN totalScore

// ========== IV. TICK SIMULATION ==========
// Same as before, but:
// - Runs on K input neurons and L output neurons
// - Input neuron values are PRESERVED (not updated during ticks)
// - Uses dynamic neighbor count: min(MAX_NEIGHBOR_NEURONS, population - 1)

FUNCTION runTickSimulation():
    FOR tick = 0 TO N-1:
        // Calculate weighted sums for all neurons
        actualNeighbors = min(MAX_NEIGHBOR_NEURONS, population - 1)
        FOR each neuron n in population:
            sum = 0
            FOR each neighbor m within actualNeighbors:
                sum += neurons[m].value × synapses[n→m].weight
            neuronValueBuffer[n] = sum

        // Update only NON-INPUT neurons
        FOR each neuron n in population:
            IF neurons[n].type != INPUT:
                neurons[n].value = clamp(neuronValueBuffer[n], -1, +1)

        // Early exit conditions
        IF allNeuronsUnchanged() OR allOutputsNonZero():
            BREAK

// ========== V. MUTATION ==========
// Same as before
FUNCTION mutate(step):
    actualNeighbors = min(MAX_NEIGHBOR_NEURONS, population - 1)
    synapseIdx = random(initValue.synapseMutation[step]) % (population × actualNeighbors)

    IF currentWeight + mutation is valid (-1, 0, +1):
        synapse[synapseIdx].weight += mutation
    ELSE:
        // Weight overflow → INSERT new neuron
        insertNeuron(synapseIdx)
        population++

    // Remove redundant neurons (all-zero incoming OR outgoing synapses)
    WHILE hasRedundantNeurons():
        removeRedundantNeurons()

// ========== MAIN LOOP ==========
FUNCTION computeScore(publicKey, nonce):
    bestScore = initialize(publicKey, nonce)
    bestANN = copy(currentANN)

    FOR s = 0 TO S-1:
        mutate(s)

        IF population >= P:
            BREAK

        newScore = inferANN()

        IF newScore > bestScore:
            bestScore = newScore
            bestANN = copy(currentANN)
        ELSE:
            currentANN = copy(bestANN)  // Rollback

    RETURN bestScore
```
