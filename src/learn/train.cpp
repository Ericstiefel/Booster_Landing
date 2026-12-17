// Trains the agent with PPO, and tests a trained one.
#include "learn/evaluate.h"
#include <algorithm>
#include <chrono>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <cstring>

static volatile std::sig_atomic_t stop_now = 0;
static void on_signal(int) { stop_now = 1; }

static void usage() {
    std::puts(
#ifdef SHIP_AGENT
        "Trains the ship's agent. Its default file is policies/ship.policy, and realistic is the same as hard.\n"
#endif
        "train [options]            learn until stopped with Ctrl+C; progress is kept\n"
        "  --out file.policy        where to save (default policies/agent.policy)\n"
        "  --minutes M              stop by itself\n"
        "  --resume file.policy     carry on from a saved agent\n"
        "  --level NAME             easy, normal, hard or realistic only (default: all mixed)\n"
        "  --envs N                 vehicles flying at once (default 16384)\n"
        "  --seed N\n"
        "train --test file.policy   fly 4096 attempts of each level and count the catches");
    std::exit(1);
}

constexpr int kExams = 2 * kCraftLevels;  // the second half begins with taking over from a person
static std::vector<Exam> examine_all(Ppo& ppo, int attempts, unsigned seed) {
    std::vector<Exam> out;
    for (int k = 0; k < kExams; ++k) {
        const int l = k % kCraftLevels;
        out.push_back(examine(ppo, l, attempts, seed, k >= kCraftLevels));
        const Exam& x = out.back();
        if (k == kCraftLevels) std::puts("    taking over from a person:");
        std::printf("    %-9s caught %5.1f%%  score %6.2f  fuel %4.1f t  touchdown %.2f m/s", level_name(l), 100 * x.caught(), x.score, x.fuel, x.touchdown);
        for (int o = CAUGHT + 1; o < OUTCOME_COUNT; ++o)
            if (x.ended[o]) std::printf(" | %s %.1f%%", outcome_name(o), 100.0f * x.ended[o] / x.attempts);
        std::puts("");
    }
    return out;
}

int main(int argc, char** argv) {
    const char *out = kCraftPolicy, *resume = nullptr, *test = nullptr;
    double minutes = 0;
    int envs = 16384;
    unsigned seed = 1;
#ifdef SHIP_AGENT
    std::vector<int> levels = {LEVEL_EASY, LEVEL_NORMAL, LEVEL_HARD, LEVEL_HARD};
#else
    std::vector<int> levels = {LEVEL_EASY, LEVEL_NORMAL, LEVEL_HARD, LEVEL_HARD,  // half of the practice on realistic
                               LEVEL_REALISTIC, LEVEL_REALISTIC, LEVEL_REALISTIC, LEVEL_REALISTIC};
#endif
    for (int i = 1; i < argc; ++i) {
        std::string a = argv[i];
        if (++i >= argc) usage();
        const char* v = argv[i];
        if (a == "--out") out = v;
        else if (a == "--minutes") minutes = std::atof(v);
        else if (a == "--resume") resume = v;
        else if (a == "--test") test = v;
        else if (a == "--envs") envs = std::atoi(v);
        else if (a == "--seed") seed = (unsigned)std::atoi(v);
        else if (a == "--level") {
            int l = 0;
            while (l < LEVEL_COUNT && std::strcmp(v, level_name(l))) ++l;
            if (l == LEVEL_COUNT) usage();
            levels = {l};
        } else usage();
    }
    if (envs < 1024 || envs > 1 << 18) usage();
    std::setvbuf(stdout, nullptr, _IONBF, 0);

    SimConfig cfg = craft_config();
    craft_level(cfg, LEVEL_NORMAL);
    cfg.autopilot = 0;
    PpoConfig pc;
    Checkpoint from;
    if (test || resume) {
        std::string err = from.load(test ? test : resume);
        if (!err.empty()) { std::fprintf(stderr, "Error: %s\n", err.c_str()); return 1; }
        pc.net = from.shape;
    }
    if (test) {
        BatchSim sim(4096, cfg);
        pc.steps = 1;
        Ppo ppo(sim, pc);
        ppo.restore(from);
        std::printf("%s, after %.0f M decisions:\n", test, from.decisions * 1e-6);
        examine_all(ppo, 4096, 12345);
        return 0;
    }

    // Attempts begin in the last seconds before a catch, then further and further back
    // as the agent gets good at what it already knows.
    StartBank bank;
#ifdef SHIP_AGENT
    const int flights = 8192 / (int)levels.size(), renew = 500;  // flown on the processor, which takes a while
    const float all = 140.0f;  // s; longer than the guidance's flights
#else
    const int flights = 12288 / (int)levels.size(), renew = 50;
    const float all = 60.0f;  // s; longer than the reference pilot's flights
#endif
    float span = 2.0f, whole = 0.0f;
    if (resume) { span = from.span; whole = from.whole; }
    auto refill = [&](unsigned s) {
        bank.fill(cfg, levels, flights, s, 0.5f);
        bank.view.span = span;
        bank.view.whole = whole;
    };
    refill(seed);
    BatchSim sim(envs, cfg);
    sim.start_from(bank, seed);
    Ppo ppo(sim, pc, seed);
    if (resume) ppo.restore(from);

    const std::string log_path = std::string(out) + ".csv", latest = std::string(out) + ".latest";
    FILE* log = std::fopen(log_path.c_str(), resume ? "a" : "w");
    if (!log) { std::fprintf(stderr, "Error: could not write %s\n", log_path.c_str()); return 1; }
    if (!resume) std::fprintf(log, "minutes,decisions,caught,reward,seconds,span,whole,kl,explained,spread,entropy,lr,easy,normal,hard,realistic,easy_score,normal_score,hard_score,realistic_score\n");
    std::printf("%d %s, %d inputs, %d actions. Ctrl+C stops and saves.\n", envs, kCraftName, OBS_COUNT, ACT_COUNT);
    std::signal(SIGINT, on_signal);

    auto keep = [&](const char* path) {
        Checkpoint c = ppo.checkpoint();
        c.span = span;
        c.whole = whole;
        std::string err = c.save(path);
        if (!err.empty()) std::fprintf(stderr, "Warning: %s\n", err.c_str());
    };
    const auto start = std::chrono::steady_clock::now();
    auto passed = [&] { return std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count() / 60; };
    float best = -1e9f;
    if (resume) {
        std::puts("Carrying on from:");
        best = 0;
        for (const Exam& x : examine_all(ppo, 1024, 777)) best += x.score / kExams;
    }
    double decisions = from.decisions;
    int flown_whole = whole >= 0.6f ? 1000 : 0;  // rounds since the starts stopped moving
    BatchStats recent;  // since the starts last moved
    for (int it = 1; !stop_now && (minutes <= 0 || passed() < minutes); ++it) {
        if (whole >= 0.6f) ++flown_whole;
        ppo.set_boldness(expf(-flown_whole / 250.0f));
        ppo.collect();
        PpoReport r = ppo.update();
        decisions += (double)envs * pc.steps;
        BatchStats s = sim.stats();
        for (int o = 0; o < OUTCOME_COUNT; ++o) recent.ended[o] += s.ended[o];
        recent.reward += s.reward;
        recent.seconds += s.seconds;

        const long long done = recent.attempts();
        const double per = done ? 1.0 / done : 0.0, caught = recent.ended[CAUGHT] * per;
        if (it % 10 == 0)
            std::printf("%5.1f min %6.0f M  starts %4.1f s back, %2.0f%% whole  caught %5.1f%%  reward %6.2f  critic %5.2f  kl %.4f  lr %.0e  spread %.2f\n",
                        passed(), decisions * 1e-6, span, 100 * whole, 100 * caught, recent.reward * per, r.explained, r.kl, r.lr, r.spread);
        std::fprintf(log, "%.3f,%.0f,%.4f,%.3f,%.2f,%.2f,%.2f,%.5f,%.3f,%.3f,%.3f,%.2e", passed(), decisions, caught, recent.reward * per,
                     recent.seconds * per, span, whole, r.kl, r.explained, r.spread, r.entropy, r.lr);
        if (it % 50 == 0) {
            auto x = examine_all(ppo, 1024, 777);
            float mean = 0;
            for (const Exam& e : x) mean += e.score / kExams;
            x.resize(kCraftLevels);  // the log has the usual starts only
            for (const Exam& e : x) std::fprintf(log, ",%.4f", e.caught());
            for (const Exam& e : x) std::fprintf(log, ",%.3f", e.score);
            keep(latest.c_str());
            if (mean > best) { best = mean; keep(out); }
            if (it % renew == 0) {
                refill(hash_u(seed, it, 31));  // new weather and places
                sim.set_starts(bank);
            }
        }
        std::fputs("\n", log);
        std::fflush(log);

        // Move the starts back, judging by enough attempts for the slow ones to count too.
        if (done >= envs) {
            if (caught > 0.7) {
                if (span < all) span = std::min(all, span * 1.15f + 0.25f);
                else whole = std::min(0.6f, whole + 0.1f);
                bank.view.span = span;
                bank.view.whole = whole;
                sim.set_starts(bank);
            }
            recent = BatchStats();
        }
    }
    keep(latest.c_str());
    std::fclose(log);
    std::printf("Stopped after %.1f min. Best agent: %s, newest: %s\n", passed(), out, latest.c_str());
    examine_all(ppo, 4096, 12345);
    return 0;
}
