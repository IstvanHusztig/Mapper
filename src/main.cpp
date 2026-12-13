// composition root: --probe <action> ... asks the per-term tool (checked first, whatever the argument count), 3 arguments (or 3 + --from-snapshot <file>) run the command line, --replay <capture> <params> replays a
// window capture, --replay-from <record> <recording> <params> ... replays from a run's record, --replay-loop-closure <capture> <params> <output> [--reject-tries i-j,...] a loop closure capture,
// --replay-passages <capture> <recording folder> <params> <output> [...] the passage stage on a loop closure capture, anything else opens the GUI

#include "app.h"
#include "cli.h"

#include "file_dialogs.h"

#include <iostream>
#include <new>
#include <stdexcept>
#include <string>
#include <vector>

int main(int argc, char *argv[])
{
    try
    {
        if (argc >= 2 && std::string(argv[1]) == "--probe")
            return run_probe(argc, argv);
        if (argc >= 2 && std::string(argv[1]) == "--replay") // with its options (per-term-probes D31), whatever the count
            return run_replay(std::vector<std::string>(argv + 2, argv + argc));
        if (argc >= 2 && std::string(argv[1]) == "--replay-from") // from a run's record (per-term-probes D32)
            return run_replay_from(std::vector<std::string>(argv + 2, argv + argc));
        if ((argc == 5 || (argc == 7 && std::string(argv[5]) == "--reject-tries")) && std::string(argv[1]) == "--replay-loop-closure")
            return run_loop_closure_replay(argv[2], argv[3], argv[4], argc == 7 ? argv[6] : nullptr);
        if (argc >= 6 && std::string(argv[1]) == "--replay-passages")
        {
            // --replay-passages <capture> <recording folder> <params> <output> [--passage-parts P] [--passage-state F --update L.I]
            const char *parts = nullptr, *state = nullptr, *update = nullptr;
            bool ok = (argc - 6) % 2 == 0;
            for (int k = 6; ok && k + 1 < argc; k += 2)
            {
                const std::string option = argv[k];
                if (option == "--passage-parts")
                    parts = argv[k + 1];
                else if (option == "--passage-state")
                    state = argv[k + 1];
                else if (option == "--update")
                    update = argv[k + 1];
                else
                    ok = false;
            }
            if (!ok)
            {
                std::cerr << "usage: dMapper --replay-passages <loop_closure_capture.bin> <recording folder> <params.toml> <output folder> "
                             "[--passage-parts stations|portions|fit] [--passage-state <file> --update <level.iteration>]" << std::endl;
                return 1;
            }
            return run_passage_replay(argv[2], argv[3], argv[4], argv[5], parts, state, update);
        }
        if (argc == 4 || (argc == 6 && std::string(argv[4]) == "--from-snapshot")) // running from the command line
            return run_cli(argc, argv);
        return run_gui(argc, argv);
    }
    // a run that ended in an exception exits with 1, so that scripts see it failed
    catch (const std::bad_alloc& e)
    {
        std::cerr << "System is out of memory : " << e.what() << std::endl;
        mandeye::fd::OutOfMemMessage();
    }
    catch (const std::exception& e)
    {
        std::cerr << "Fatal error: " << e.what() << std::endl;
    }
    catch (...)
    {
        std::cerr << "Unknown fatal error occurred." << std::endl;
    }
    return 1;
}