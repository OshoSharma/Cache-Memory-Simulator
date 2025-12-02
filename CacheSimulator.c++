// CacheSimulator.cpp
// Compile: g++ -std=c++17 -O2 CacheSimulator.cpp -o CacheSimulator
// Run: ./CacheSimulator data/memory_accesses.txt

#include <bits/stdc++.h>
using namespace std;
using ull = unsigned long long;

enum class MappingType { DIRECT, SET_ASSOC, FULLY_ASSOC };
enum class ReplacementType { FIFO, LRU, LFU };

struct CacheConfig {
    int blockSize = 4;        // bytes per block (for addressing granularity)
    int numSets = 16;         // number of sets
    int associativity = 1;    // ways per set
    MappingType mapping = MappingType::SET_ASSOC;
    ReplacementType repl = ReplacementType::LRU;
    double hitLatency = 1.0;  // arbitrary units
    double missLatency = 100.0;
};

struct CacheBlock {
    long long tag = -1;
    bool valid = false;
    long long lastUsed = 0;      // for LRU (timestamp)
    long long freq = 0;          // for LFU
    long long insertOrder = 0;   // for FIFO (monotonic counter)
};

struct Metrics {
    long long accesses = 0;
    long long hits = 0;
    long long misses = 0;
    double totalAccessTime = 0.0;

    void addAccess(bool hit, double hitLat, double missLat) {
        accesses++;
        if (hit) {
            hits++;
            totalAccessTime += hitLat;
        } else {
            misses++;
            totalAccessTime += missLat;
        }
    }
    double hitRate() const { return accesses ? (double)hits / accesses : 0.0; }
    double avgAccessTime() const { return accesses ? totalAccessTime / accesses : 0.0; }
};

class ReplacementPolicy {
public:
    virtual int selectVictim(const vector<CacheBlock>& blocks) = 0;
    virtual ~ReplacementPolicy() = default;
};

class FIFO_Policy : public ReplacementPolicy {
public:
    int selectVictim(const vector<CacheBlock>& blocks) override {
        // choose smallest insertOrder among valid blocks, or first invalid
        int idx = -1;
        long long minOrder = LLONG_MAX;
        for (int i = 0; i < (int)blocks.size(); ++i) {
            if (!blocks[i].valid) return i; // empty slot
            if (blocks[i].insertOrder < minOrder) {
                minOrder = blocks[i].insertOrder;
                idx = i;
            }
        }
        return idx;
    }
};

class LRU_Policy : public ReplacementPolicy {
public:
    int selectVictim(const vector<CacheBlock>& blocks) override {
        int idx = -1;
        long long minLastUsed = LLONG_MAX;
        for (int i = 0; i < (int)blocks.size(); ++i) {
            if (!blocks[i].valid) return i;
            if (blocks[i].lastUsed < minLastUsed) {
                minLastUsed = blocks[i].lastUsed;
                idx = i;
            }
        }
        return idx;
    }
};

class LFU_Policy : public ReplacementPolicy {
public:
    int selectVictim(const vector<CacheBlock>& blocks) override {
        int idx = -1;
        long long minFreq = LLONG_MAX;
        long long tieOrder = LLONG_MAX;
        for (int i = 0; i < (int)blocks.size(); ++i) {
            if (!blocks[i].valid) return i;
            if (blocks[i].freq < minFreq) {
                minFreq = blocks[i].freq;
                tieOrder = blocks[i].insertOrder;
                idx = i;
            } else if (blocks[i].freq == minFreq) {
                // tie-breaker: older insertion (FIFO)
                if (blocks[i].insertOrder < tieOrder) {
                    tieOrder = blocks[i].insertOrder;
                    idx = i;
                }
            }
        }
        return idx;
    }
};

class CacheSet {
public:
    vector<CacheBlock> blocks;
    unique_ptr<ReplacementPolicy> policy;
    long long globalCounterRef; // reference to global time counter for insertOrder usage

    CacheSet(int associativity, ReplacementType rtype, long long &globalCounter)
        : blocks(associativity), globalCounterRef(globalCounter)
    {
        switch (rtype) {
            case ReplacementType::FIFO: policy = make_unique<FIFO_Policy>(); break;
            case ReplacementType::LRU:  policy = make_unique<LRU_Policy>(); break;
            case ReplacementType::LFU:  policy = make_unique<LFU_Policy>(); break;
        }
    }

    // returns true if hit
    bool access(long long tag, long long currentTime) {
        for (auto &b : blocks) {
            if (b.valid && b.tag == tag) {
                // hit: update metadata
                b.lastUsed = currentTime;
                b.freq += 1;
                return true;
            }
        }
        // miss: place into victim slot
        int victim = policy->selectVictim(blocks);
        // replace
        blocks[victim].tag = tag;
        blocks[victim].valid = true;
        blocks[victim].lastUsed = currentTime;
        blocks[victim].freq = 1;
        blocks[victim].insertOrder = ++globalCounterRef;
        return false;
    }
};

class CacheMemory {
private:
    CacheConfig cfg;
    vector<CacheSet> sets;
    Metrics metrics;
    long long timeStamp = 0; // increments per access
    long long insertionCounter = 0;

public:
    CacheMemory(const CacheConfig &config)
      : cfg(config)
    {
        // Adjust mapping: interpret fully associative as single set with associativity = total blocks
        if (cfg.mapping == MappingType::FULLY_ASSOC) {
            // make numSets = 1 and associativity = original numSets * associativity (interpret user intent)
            // But if user provided numSets==1 and associativity set accordingly that's fine.
            // We'll leave numSets=1 for fully associative; user can set associativity to a large value.
            if (cfg.numSets < 1) cfg.numSets = 1;
        }
        sets.reserve(cfg.numSets);
        for (int i = 0; i < cfg.numSets; ++i) {
            sets.emplace_back(cfg.associativity, cfg.repl, insertionCounter);
        }
    }

    // Helper: compute block number, set index, and tag based on mapping
    void decodeAddress(long long address, long long &blockNumber, int &setIndex, long long &tag) {
        blockNumber = address / cfg.blockSize;
        if (cfg.mapping == MappingType::DIRECT) {
            setIndex = blockNumber % cfg.numSets;
            tag = blockNumber / cfg.numSets;
        } else if (cfg.mapping == MappingType::SET_ASSOC) {
            setIndex = blockNumber % cfg.numSets;
            tag = blockNumber / cfg.numSets;
        } else { // FULLY_ASSOC
            setIndex = 0;
            tag = blockNumber; // entire block number as tag
        }
    }

    void simulate(const vector<long long>& accesses) {
        for (auto addr : accesses) {
            timeStamp++;
            long long blockNum;
            int setIndex;
            long long tag;
            decodeAddress(addr, blockNum, setIndex, tag);
            bool hit = sets[setIndex].access(tag, timeStamp);
            metrics.addAccess(hit, cfg.hitLatency, cfg.missLatency);
        }
    }

    void printStats(ostream &os = cout) {
        os << "==== Cache Simulator Stats ====\n";
        os << "Mapping: " << mappingName() << "\n";
        os << "Replacement: " << replName() << "\n";
        os << "Block size: " << cfg.blockSize << " bytes\n";
        os << "Num sets: " << cfg.numSets << "\n";
        os << "Associativity: " << cfg.associativity << "\n\n";

        os << "Accesses: " << metrics.accesses << "\n";
        os << "Hits: " << metrics.hits << "\n";
        os << "Misses: " << metrics.misses << "\n";
        os << fixed << setprecision(4);
        os << "Hit rate: " << metrics.hitRate() * 100.0 << " %\n";
        os << "Avg access time: " << metrics.avgAccessTime() << " units\n";
        os << "===============================\n";
    }

    string mappingName() const {
        switch (cfg.mapping) {
            case MappingType::DIRECT: return "Direct";
            case MappingType::SET_ASSOC: return "Set-Associative";
            case MappingType::FULLY_ASSOC: return "Fully-Associative";
        }
        return "Unknown";
    }
    string replName() const {
        switch (cfg.repl) {
            case ReplacementType::FIFO: return "FIFO";
            case ReplacementType::LRU: return "LRU";
            case ReplacementType::LFU: return "LFU";
        }
        return "Unknown";
    }
};

// ----------------- Utilities: load addresses -----------------
vector<long long> loadAccessesFromFile(const string &path) {
    vector<long long> v;
    ifstream ifs(path);
    if (!ifs.is_open()) {
        cerr << "Failed to open file: " << path << "\n";
        return v;
    }
    long long x;
    while (ifs >> x) v.push_back(x);
    return v;
}

// ----------------- Example main (CLI) -----------------
int main(int argc, char** argv) {
    if (argc < 2) {
        cout << "Usage: " << argv[0] << " path/to/memory_accesses.txt\n";
        cout << "Each line in file: a (unsigned integer) memory address\n";
        return 1;
    }

    string path = argv[1];
    vector<long long> accesses = loadAccessesFromFile(path);
    if (accesses.empty()) {
        cerr << "No accesses loaded. Exiting.\n";
        return 1;
    }

    // ---------- Configure cache here (or extend to parse CLI args) ----------
    CacheConfig cfg;
    cfg.blockSize = 16;           // bytes
    cfg.numSets = 8;              // sets
    cfg.associativity = 2;        // 2-way set associative
    cfg.mapping = MappingType::SET_ASSOC;   // DIRECT, SET_ASSOC, FULLY_ASSOC
    cfg.repl = ReplacementType::LRU;        // FIFO, LRU, LFU
    cfg.hitLatency = 1.0;
    cfg.missLatency = 50.0;

    // -----------------------------------------------------------------------
    CacheMemory cache(cfg);
    cache.simulate(accesses);
    cache.printStats();

    return 0;
}
