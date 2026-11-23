#include "../include/track_output.hpp"
#include <iostream>

int main(int argc, char **argv) {
    if (argc != 3 || std::string(argv[1]).rfind("/dev/pts/", 0) != 0) {
        std::cerr << "Virtual PTY test only: track_transport /dev/pts/N normal|lost|stall|drop|wrong\n";
        return 2;
    }
    try {
        std::atomic<bool> signal{false};
        const std::string mode = argv[2];
        OutputController output(argv[1], true, false, 1500, 150, signal);
        for (int i = 0; i < 20 && output.alive(); ++i) {
            output.publish(true, Clock::now(), {8, 800});
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
        }
        if (mode == "lost") output.publish(false, Clock::now(), {8, 800});
        if (mode != "normal") std::this_thread::sleep_for(std::chrono::milliseconds(350));
        // A valid image arriving after a latched fault must never re-enable motion.
        if (mode == "lost" || mode == "stall") output.publish(true, Clock::now(), {8, 800});
        output.stop();
        const bool expectedFault = mode != "normal";
        if (output.failure().empty() == expectedFault ||
            ((mode == "normal" || mode == "lost" || mode == "stall") && !output.stopped()))
            throw std::runtime_error("Unexpected controller fault/stop result: " + output.failure());
        std::cout << "PASS: " << mode << " acks=" << output.ackCount()
                  << " fault=" << output.failure() << " stop=" << output.stopped() << '\n';
        return 0;
    } catch (const std::exception &error) { std::cerr << error.what() << '\n'; return 1; }
}
