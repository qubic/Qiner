#pragma once

#include "score_common.h"
#include "rating.h"
#include "K12AndKeyUtil.h"
#include "task_file.h"

#include <cassert>
#include <cstdint>
#include <cstring>
#include <vector>

// bpp9000 scorer: autonomous recurrent ternary network (trits {0,1,2}, 2 = UNKNOWN)
namespace score_bpp9000
{

static constexpr unsigned long long NUMBER_OF_INPUT_NEURONS = 18;
static constexpr unsigned long long NUMBER_OF_OUTPUT_NEURONS = 1;
// Population and advance gate must equal the node's (core public_settings.h). A test network built with
// other values needs a miner built with the same -DQINER_BPP9000_POPULATION / -DQINER_BPP9000_ADVANCE_THRESHOLD.
#ifndef QINER_BPP9000_POPULATION
#define QINER_BPP9000_POPULATION 1024
#endif
#ifndef QINER_BPP9000_ADVANCE_THRESHOLD
#define QINER_BPP9000_ADVANCE_THRESHOLD 3504
#endif
static constexpr unsigned long long POPULATION_THRESHOLD = QINER_BPP9000_POPULATION;
static constexpr unsigned long long NUMBER_OF_NEIGHBORS = 2;
static constexpr unsigned long long NUMBER_OF_MUTATIONS = 1000;
static constexpr unsigned long long MAX_NUMBER_OF_TICKS = 100000;

static constexpr unsigned int MAX_CHANGES_PER_STEP = 10;
static constexpr unsigned long long SEQUENCE_LENGTH = 24 * 365 + 24 * 7;
static constexpr unsigned long long WINDOW_WIDTH = 24 * 365;
static constexpr unsigned long long NUMBER_OF_WINDOWS = SEQUENCE_LENGTH - WINDOW_WIDTH;

// How far the frame may slide: production predicts one week ahead.
static constexpr unsigned long long SHIFT_CAP = 24 * 7;

// The shift advances while the error of the production frame stays at or below this gate.
static constexpr unsigned int ADVANCE_THRESHOLD = QINER_BPP9000_ADVANCE_THRESHOLD;

// Frame-0 floor. The score is an error inside ONE frame, so it lands in [0, WINDOW_WIDTH].
// The node sends the epoch's value in its epoch context; this is the mainnet default.
static constexpr unsigned int SOLUTION_THRESHOLD = (ADVANCE_THRESHOLD < 4350) ? 4350 : (ADVANCE_THRESHOLD + 1);

// Rewiring is the only mutation. nonce[1] bits 4-5 must be 2.
static constexpr unsigned char BPP9000_MODE_WIRING = 2;

template <
    unsigned long long numberOfInputNeurons,
    unsigned long long numberOfOutputNeurons,
    unsigned long long sequenceLength,
    unsigned long long windowWidth,
    unsigned long long maxNumberOfTicks,
    unsigned long long numberOfNeighbors,
    unsigned long long populationThreshold,
    unsigned long long numberOfMutations,
    unsigned int solutionThreshold,
    unsigned long long shiftCapParam>
struct Miner
{
    static constexpr unsigned long long maxNumberOfNeurons = populationThreshold;
    // Number of graded emits the network must produce.
    static constexpr unsigned long long numberOfWindows = sequenceLength - windowWidth;

    static constexpr unsigned long long topoBlockSize =
        (numberOfInputNeurons + numberOfOutputNeurons + 1 + populationThreshold * numberOfNeighbors) * sizeof(uint32_t);
    static constexpr unsigned long long dataBlockSize =
        sequenceLength * (((numberOfInputNeurons + task_file::TRITS_PER_BYTE - 1) / task_file::TRITS_PER_BYTE)
                          + ((numberOfOutputNeurons + task_file::TRITS_PER_BYTE - 1) / task_file::TRITS_PER_BYTE));

    static constexpr unsigned char TRIT_UNKNOWN = 2;
    static constexpr unsigned int INFINITE_ERROR = 0xFFFFFFFFU;
    static constexpr unsigned int INVALID_SCORE_VALUE = 0xFFFFFFFFU;   // non-canonical ant nonce
    static constexpr unsigned long long lutSize = 9;   // 3^numberOfNeighbors, base-3 index t0 + 3*t1
    // The graded neuron. A tick on which it is not UNKNOWN is an emit.
    static constexpr unsigned long long outputNeuron = 0;

    // advanceThreshold: the shift advances while the frame error stays at or below it. On the production
    // frame it is the node's gate; configs with another frame width keep one third of their frame.
    static constexpr unsigned int advanceThreshold =
        (windowWidth == WINDOW_WIDTH) ? ADVANCE_THRESHOLD : (unsigned int)(windowWidth / 3);
    // shiftCap: how far the frame may slide. Production predicts one week ahead, so 24 * 7.
    static constexpr unsigned long long shiftCap = shiftCapParam;

    static constexpr unsigned long long numberOfLinks = populationThreshold * numberOfNeighbors;

    static_assert(numberOfNeighbors == 2, "the LUT index is hardcoded for 2 neighbors");
    static_assert(numberOfOutputNeurons == 1, "score() grades only output neuron 0");
    static_assert(numberOfWindows >= 1 && numberOfWindows < sequenceLength, "the frame must leave targets after it");
    static_assert(shiftCap >= 1 && shiftCap <= numberOfWindows, "shiftCap must be positive and keep the last frame inside the data");
    static_assert(maxNumberOfTicks > shiftCap + windowWidth, "maxNumberOfTicks must exceed the deepest emit count so all emits can fit");
    static_assert(advanceThreshold < windowWidth, "the advance gate must be reachable inside one frame");
    // The frame-0 floor sits between the advance gate and the frame width.
    static_assert(solutionThreshold > advanceThreshold && solutionThreshold < windowWidth, "the frame-0 floor must admit some root and still reject the worst");
    static_assert(populationThreshold <= 65536, "ANN.neighbor is a 16-bit transfer index");

    // Per-identity root material, drawn from the pubkey seed. Trits are one byte each (read as bytes); each
    // wiring link is one unsigned long long, read back at the same width random2 writes and reduced % population.
    struct RootMaterial
    {
        unsigned char lut[maxNumberOfNeurons * lutSize];
        unsigned long long wire[numberOfLinks];
    };
    static_assert(sizeof(RootMaterial)
            == maxNumberOfNeurons * lutSize + numberOfLinks * sizeof(unsigned long long),
        "RootMaterial must be padding-free");
    static constexpr unsigned long long mutationSeedCount = numberOfMutations * MAX_CHANGES_PER_STEP;
    // The draw is rounded up to a whole 64-byte block for random2; the walk reads only the first mutationSeedCount.
    static constexpr unsigned long long mutationSeedPaddedCount =
        ((mutationSeedCount * sizeof(unsigned long long) + 63) / 64) * 64 / sizeof(unsigned long long);

    // The exchanged form: byte-identical to core's ANN. The wiring (uint16 per link) and the LUTs (one trit
    // per byte). Every neuron starts at UNKNOWN, so there is no start state.
    struct ANN
    {
        unsigned short neighbor[numberOfLinks];
        unsigned char lut[maxNumberOfNeurons * lutSize];
    };
    static_assert(sizeof(ANN) == numberOfLinks * sizeof(unsigned short) + maxNumberOfNeurons * lutSize,
        "ANN must be padding-free");

    // The random2 pool the scorer reads.
    // initialize()/initializeFromMemory() point it at the owned poolVec; setPool() points it at a
    // caller-owned pool shared read-only across threads (the ant-colony path builds it once and shares it).
    std::vector<unsigned char> poolVec;
    const unsigned char* pRandom2Pool = nullptr;

    void setPool(const unsigned char* pool)
    {
        pRandom2Pool = pool;
    }

    // Task data.
    unsigned char topoBlockBuf[topoBlockSize];
    unsigned char dataBlockBuf[dataBlockSize];
    unsigned char inputs[sequenceLength][numberOfInputNeurons];   // filled by unpackDataBlock, unused
    unsigned char outputs[sequenceLength][numberOfOutputNeurons]; // the target output sequence

    // Working state the walk mutates and scores.
    uint32_t neighborIndices[numberOfLinks];
    unsigned char curLut[maxNumberOfNeurons * lutSize];

    uint32_t prevNeighborIndices[numberOfLinks];
    unsigned char prevLut[maxNumberOfNeurons * lutSize];
    uint32_t bestNeighborIndices[numberOfLinks];
    unsigned char bestLut[maxNumberOfNeurons * lutSize];

    // Rolling-frame position: score() grades [shift, shift+windowWidth). Holds the committed shift
    // once the walk returns.
    unsigned long long shift = 0;
    // Last frame a walk may reach: the frames after it have no targets yet. Set by the entry points.
    unsigned long long shiftLimit = shiftCap;
    // Rating of the network the walk starts from (the parent; the root for a standalone walk) on the
    // walk's own frames, before any mutation.
    Rating parentRating = { Rating::INVALID_ERROR, 0 };

    // Score scratch buffers.
    unsigned char neuronOut[maxNumberOfNeurons];
    unsigned char neuronPrev[maxNumberOfNeurons];

    // Per-identity root material (from the pubkey seed).
    RootMaterial rootMaterial;
    // The walk's mutation seeds (from pubkey + nonce + anchor).
    unsigned long long mutationSeed[mutationSeedPaddedCount];

    // Task loading.
    bool initialize(unsigned char* miningSeed, const char* taskFilePath)
    {
        poolVec.resize(POOL_VEC_PADDING_SIZE);
        generateRandom2Pool(miningSeed, poolVec.data());
        pRandom2Pool = poolVec.data();
        return loadTaskData(taskFilePath);
    }

    bool initializeFromMemory(unsigned char* miningSeed, const unsigned char* topoBlock, const unsigned char* dataBlock)
    {
        poolVec.resize(POOL_VEC_PADDING_SIZE);
        generateRandom2Pool(miningSeed, poolVec.data());
        pRandom2Pool = poolVec.data();
        return loadTaskFromMemory(topoBlock, dataBlock);
    }

    // Load + validate the unified task file: check dims, read each block, verify its hash, parse.
    bool loadTaskData(const char* taskFilePath)
    {
        task_file::TaskFileHeader header;
        if (!task_file::readTaskFileHeader(taskFilePath, &header))
        {
            return false;
        }
        if (header.magic != task_file::MAGIC ||
            header.version != task_file::VERSION ||
            header.numInputTrits != numberOfInputNeurons ||
            header.numOutputTrits != numberOfOutputNeurons ||
            header.numPairs < sequenceLength
#if BPP9000_TASK_HAS_TOPOLOGY
            || header.population != populationThreshold
            || header.numNeighbors != numberOfNeighbors
#endif
            )
        {
            return false;
        }

        unsigned char hash[task_file::DATA_HASH_SIZE];
        // Size the topology skip from the file's own header, so a task written at any population loads.
        const unsigned long long topoBytes = task_file::topologyBytes(
            header.numInputTrits, header.numOutputTrits, header.population, header.numNeighbors);

#if BPP9000_TASK_HAS_TOPOLOGY
        if (!task_file::readTaskFileBlock(taskFilePath, sizeof(task_file::TaskFileHeader), topoBlockBuf, topoBytes))
        {
            return false;
        }
        KangarooTwelve(topoBlockBuf, (unsigned int)topoBytes, hash, task_file::DATA_HASH_SIZE);
        if (memcmp(hash, header.topologyHash, task_file::DATA_HASH_SIZE) != 0)
        {
            return false;
        }
#endif

        if (!task_file::readTaskFileBlock(taskFilePath, sizeof(task_file::TaskFileHeader) + topoBytes, dataBlockBuf, dataBlockSize))
        {
            return false;
        }
        KangarooTwelve(dataBlockBuf, (unsigned int)dataBlockSize, hash, task_file::DATA_HASH_SIZE);
        if (memcmp(hash, header.dataHash, task_file::DATA_HASH_SIZE) != 0)
        {
            return false;
        }
        return loadTargetSequence(dataBlockBuf);
    }

    // In-memory task load: the network is derived per identity, so only the target output sequence is read
    // from the data block. The topology block is unused.
    bool loadTaskFromMemory(const unsigned char* topoBlock, const unsigned char* dataBlock)
    {
        (void)topoBlock;
        return loadTargetSequence(dataBlock);
    }

    // Replaces the first count targets with the given 0/1 values, one byte per target: the task data
    // a node hands out for an anchor tick.
    bool loadTaskTargets(const unsigned char* targets, unsigned long long count)
    {
        if (count > sequenceLength)
        {
            return false;
        }
        for (unsigned long long t = 0; t < count; ++t)
        {
            outputs[t][0] = targets[t];
        }
        return true;
    }

    // Keep only the output column of each row as the target sequence; the input column is skipped.
    bool loadTargetSequence(const unsigned char* dataBlock)
    {
        if (!task_file::unpackDataBlock(numberOfInputNeurons, numberOfOutputNeurons, sequenceLength, dataBlock, &inputs[0][0], &outputs[0][0]))
        {
            return false;
        }
        return true;
    }

    bool validateTopology()
    {
        for (unsigned long long i = 0; i < numberOfLinks; ++i)
        {
            if (neighborIndices[i] >= populationThreshold)
            {
                return false;
            }
        }
        return true;
    }

    // nonce[1] layout: bits 0-3 = L in [1, MAX_CHANGES_PER_STEP], bits 4-5 = BPP9000_MODE_WIRING, bits 6-7 = 0.
    static unsigned int changesPerStep(const unsigned char* nonce)
    {
        return nonce[1] & 0x0F;
    }

    static bool isCanonicalNonceCommon(const unsigned char* nonce)
    {
        const unsigned int L = nonce[1] & 0x0F;
        const unsigned char mode = (unsigned char)((nonce[1] >> 4) & 0x03);
        return (nonce[0] == AlgoType::Bpp9000)
            && (L >= 1)
            && (L <= MAX_CHANGES_PER_STEP)
            && (mode == BPP9000_MODE_WIRING)
            && ((nonce[1] & 0xC0) == 0);
    }

    static bool isCanonicalStandaloneNonce(const unsigned char* nonce)
    {
        return isCanonicalNonceCommon(nonce) && (nonce[2] == 0);
    }

    static bool isCanonicalAntNonce(const unsigned char* nonce)
    {
        return isCanonicalNonceCommon(nonce) && (nonce[2] <= numberOfMutations);
    }

    // Every neuron starts at UNKNOWN. Emits shift+windowWidth outputs, grades only [shift, shift+windowWidth).
    // Times out at maxNumberOfTicks.
    unsigned int score()
    {
        for (unsigned long long n = 0; n < populationThreshold; ++n)
        {
            neuronOut[n] = TRIT_UNKNOWN;
        }

        unsigned int failures = 0;
        unsigned long long counter = 0;
        unsigned long long ticks = 0;
        while (counter < shift + windowWidth)
        {
            if (++ticks >= maxNumberOfTicks)
            {
                return INFINITE_ERROR;
            }

            memcpy(neuronPrev, neuronOut, sizeof(neuronPrev));
            for (unsigned long long n = 0; n < populationThreshold; ++n)
            {
                const unsigned long long t0 = neuronPrev[neighborIndices[n * numberOfNeighbors + 0]];
                const unsigned long long t1 = neuronPrev[neighborIndices[n * numberOfNeighbors + 1]];
                neuronOut[n] = curLut[n * lutSize + (t0 + 3 * t1)];
            }

            if (neuronOut[outputNeuron] != TRIT_UNKNOWN)
            {
                if (counter >= shift && neuronOut[outputNeuron] != outputs[counter][0])
                {
                    failures++;
                }
                counter++;
            }
        }
        return failures;
    }

    // Output trit of emits [first, first + count) of a network, run from all neurons at UNKNOWN.
    // An emit the network does not reach within maxNumberOfTicks stays TRIT_UNKNOWN.
    // Loads the network into the engine: call it between walks, not inside one.
    void collectOutputs(const ANN& ann, unsigned long long first, unsigned long long count, unsigned char* collected)
    {
        memset(collected, TRIT_UNKNOWN, count);
        expand(ann);
        for (unsigned long long n = 0; n < populationThreshold; ++n)
        {
            neuronOut[n] = TRIT_UNKNOWN;
        }

        unsigned long long counter = 0;
        unsigned long long ticks = 0;
        while (counter < first + count)
        {
            if (++ticks >= maxNumberOfTicks)
            {
                return;
            }

            memcpy(neuronPrev, neuronOut, sizeof(neuronPrev));
            for (unsigned long long n = 0; n < populationThreshold; ++n)
            {
                const unsigned long long t0 = neuronPrev[neighborIndices[n * numberOfNeighbors + 0]];
                const unsigned long long t1 = neuronPrev[neighborIndices[n * numberOfNeighbors + 1]];
                neuronOut[n] = curLut[n * lutSize + (t0 + 3 * t1)];
            }

            if (neuronOut[outputNeuron] != TRIT_UNKNOWN)
            {
                if (counter >= first)
                {
                    collected[counter - first] = neuronOut[outputNeuron];
                }
                counter++;
            }
        }
    }

    // One rewiring per seed: the link moves to a different neuron.
    void mutateWiring(unsigned long long mutationSeedValue)
    {
        const unsigned long long flatSlot = mutationSeedValue % numberOfLinks;
        uint32_t target = (uint32_t)((mutationSeedValue / numberOfLinks) % populationThreshold);
        const uint32_t previous = neighborIndices[flatSlot];
        while (target == previous)
        {
            target = (uint32_t)((target + 1) % populationThreshold);
        }
        neighborIndices[flatSlot] = target;
    }

    // Fill the root material (LUTs, wiring) from the pubkey seed in one draw.
    void deriveRootMaterial(const unsigned char* seed)
    {
        unsigned char rootHash[32];
        KangarooTwelve(seed, 32, rootHash, 32);
        random2(rootHash, pRandom2Pool, (unsigned char*)&rootMaterial, sizeof(rootMaterial));
    }

    // Mutation-walk seeds. nonce[0..2] (algo/L/mode/K) are zeroed out of the hash so they do not reseed the
    // walk; anchorTickDigest is null for standalone, the anchor tick for an ant child.
    void deriveMutationSeeds(const unsigned char* publicKey, const unsigned char* nonce, const unsigned char* anchorTickDigest)
    {
        unsigned char searchHash[32];
        unsigned char combined[96];
        memcpy(combined, publicKey, 32);
        memcpy(combined + 32, nonce, 32);
        combined[32] = 0;
        combined[33] = 0;
        combined[34] = 0;
        unsigned int combinedSize = 64;
        if (anchorTickDigest != nullptr)
        {
            memcpy(combined + 64, anchorTickDigest, 32);
            combinedSize = 96;
        }
        KangarooTwelve(combined, combinedSize, searchHash, 32);
        random2(searchHash, pRandom2Pool, (unsigned char*)&mutationSeed, sizeof(mutationSeed));
    }

    // Load the root material into the working state (LUTs, wiring), absolute by neuron index.
    void applyRootMaterial()
    {
        for (unsigned long long i = 0; i < maxNumberOfNeurons * lutSize; ++i)
        {
            curLut[i] = (unsigned char)(rootMaterial.lut[i] % 3);
        }
        for (unsigned long long i = 0; i < numberOfLinks; ++i)
        {
            neighborIndices[i] = (uint32_t)(rootMaterial.wire[i] % populationThreshold);
        }
    }

    void compact(ANN& out) const
    {
        for (unsigned long long i = 0; i < numberOfLinks; ++i)
        {
            out.neighbor[i] = (unsigned short)neighborIndices[i];
        }
        memcpy(out.lut, curLut, sizeof(out.lut));
    }

    void expand(const ANN& src)
    {
        for (unsigned long long i = 0; i < numberOfLinks; ++i)
        {
            neighborIndices[i] = src.neighbor[i];
        }
        memcpy(curLut, src.lut, sizeof(curLut));
    }

    void getBestANN(ANN& out) const
    {
        for (unsigned long long i = 0; i < numberOfLinks; ++i)
        {
            out.neighbor[i] = (unsigned short)bestNeighborIndices[i];
        }
        memcpy(out.lut, bestLut, sizeof(out.lut));
    }

    void snapshotPrev()
    {
        memcpy(prevNeighborIndices, neighborIndices, sizeof(prevNeighborIndices));
        memcpy(prevLut, curLut, sizeof(prevLut));
    }

    void rollbackPrev()
    {
        memcpy(neighborIndices, prevNeighborIndices, sizeof(neighborIndices));
        memcpy(curLut, prevLut, sizeof(curLut));
    }

    void snapshotBest()
    {
        memcpy(bestNeighborIndices, neighborIndices, sizeof(bestNeighborIndices));
        memcpy(bestLut, curLut, sizeof(bestLut));
    }

    // Scores the frame at the current shift and advances while the network masters it. Stops when it
    // cannot master a frame, or at shiftLimit. Returns the rating reached.
    Rating advanceShift()
    {
        for (;;)
        {
            const unsigned int frameError = score();
            if (frameError > advanceThreshold)
            {
                return Rating{ frameError, (unsigned int)shift };   // cannot master this frame
            }
            if (shift >= shiftLimit)
            {
                return Rating{ frameError, (unsigned int)shift };   // no targets beyond this frame
            }
            shift++;
        }
    }

    // L mutations/step, explore for K steps then exploit, one-step rollback of the network and shift.
    // Returns the best-ever rating, leaving that network in best*.
    Rating computeScoreFromCurrent(unsigned int L, unsigned long long K)
    {
        Rating cur = advanceShift();
        Rating best = cur;
        parentRating = cur;
        snapshotBest();

        for (unsigned long long s = 0; s < numberOfMutations; ++s)
        {
            snapshotPrev();
            const unsigned long long prevShift = shift;

            for (unsigned int i = 0; i < L; ++i)
            {
                mutateWiring(mutationSeed[s * MAX_CHANGES_PER_STEP + i]);
            }

            const Rating r = advanceShift();

            // A timed-out rollout is never accepted.
            if (s < K)
            {
                // Anti-attractor: worse-or-equal error only; records nothing.
                if (r.isValid() && r.errorWorseOrEqual(cur))
                {
                    cur = r;
                }
                else
                {
                    rollbackPrev();
                    shift = prevShift;
                }
            }
            else
            {
                // Takes anything no worse than where the walk stands.
                if (r.isValid() && r.isNotWorseThan(cur))
                {
                    cur = r;
                }
                else
                {
                    rollbackPrev();
                    shift = prevShift;
                }

                // Records on the same test as the accept above.
                if (cur.isValid() && cur.isNotWorseThan(best))
                {
                    best = cur;
                    snapshotBest();
                }
            }
        }

        shift = best.shift;
        return best;
    }

    // Standalone: root from the pubkey, walk with K = 0 (no explore). A non-canonical nonce rates worst.
    Rating computeScore(unsigned char* publicKey, unsigned char* nonce)
    {
        if (!isCanonicalStandaloneNonce(nonce))
        {
            parentRating = Rating::worst();
            return Rating::worst();
        }
        const unsigned int L = changesPerStep(nonce);

        deriveRootMaterial(publicKey);
        deriveMutationSeeds(publicKey, nonce, nullptr);
        applyRootMaterial();

        shift = 0;   // standalone has no parent, so the frame starts at the first window
        shiftLimit = shiftCap;
        return computeScoreFromCurrent(L, 0);
    }

    bool findSolution(unsigned char* publicKey, unsigned char* nonce, unsigned int& outScore)
    {
        const Rating rating = computeScore(publicKey, nonce);
        outScore = rating.error;
        return rating.isValid() && rating.clearsFloor(solutionThreshold);
    }

    // Ant colony: the identity's root, each identity's tree starts from its own root.
    void deriveRootANN(const unsigned char* rootSeed, ANN& out)
    {
        deriveRootMaterial(rootSeed);
        applyRootMaterial();
        compact(out);
    }

    // Ant colony: inherit the parent's network and shift, then walk with the child's own seeds.
    // limit is the last frame whose targets are loaded: the shift limit the node gives for the anchor tick.
    Rating computeScoreFromParent(const ANN& parentANN, unsigned long long parentShift,
                                        const unsigned char* publicKey,
                                        const unsigned char* nonce, const unsigned char* anchorTickDigest,
                                        unsigned long long limit = shiftCap)
    {
        parentRating = Rating::worst();
        if (!isCanonicalAntNonce(nonce) || limit > shiftCap || parentShift > limit)
        {
            return Rating::worst();
        }
        shiftLimit = limit;

        expand(parentANN);
        if (!validateTopology())
        {
            return Rating::worst();
        }
        deriveMutationSeeds(publicKey, nonce, anchorTickDigest);

        const unsigned int L = changesPerStep(nonce);
        const unsigned long long K = nonce[2];

        shift = parentShift;   // inherit; the root's children start at 0
        return computeScoreFromCurrent(L, K);
    }
};

}
