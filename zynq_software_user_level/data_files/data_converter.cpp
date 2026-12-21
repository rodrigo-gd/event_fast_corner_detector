/**
 * @file convert_events.cpp
 * @brief Converts raw dataset event lines to 64-bit packed values compatible with the DMA system.
 *
 * This utility parses each event line from a dataset (e.g., DVS events in plain text),
 * and encodes it into a packed 64-bit format to be processed by the DMA pipeline.
 *
 * The format used is:
 * - 15 bits for x coordinate
 * - 15 bits for y coordinate
 * - 2 bits for polarity
 * - 32 bits for timestamp (in microseconds)
 *
 * The result is saved as one decimal-encoded 64-bit integer per line, which can then
 * be memory-mapped and streamed to the FPGA hardware.
 *
 * @note This tool is essential for preparing dataset files for testing or emulation mode,
 *       where pre-recorded data must be injected into the DMA buffers as if coming from a real sensor.
 * 
 * @author Rodrigo Gordillo Durán
 */

#include <iostream>
#include <fstream>
#include <sstream>
#include <bitset>
#include <cstdint>

/**
 * @brief Appends a fixed number of bits from a value to a binary string.
 * 
 * @param out Output string that accumulates the binary bits.
 * @param value Integer value to convert.
 * @param bits Number of least significant bits to take from the value.
 */
void write_binary(std::string& out, uint64_t value, int bits) {
    std::bitset<64> bin(value);
    std::string bin_str = bin.to_string();
    out += bin_str.substr(64 - bits); // Append the least-significant `bits` bits
}

/**
 * @brief Converts a binary string into a decimal (uint64_t) value.
 * 
 * @param bin_str Input binary string (up to 64 bits).
 * @return uint64_t Equivalent decimal value.
 */
uint64_t binary_string_to_decimal(const std::string& bin_str) {
    std::bitset<64> bin(bin_str);
    return bin.to_ullong();
}

/**
 * @brief Main entry point. Processes event lines and outputs packed 64-bit integers.
 * 
 * @return int Exit status (0 on success, 1 on failure).
 */
int main() {
    std::ifstream infile("./events.txt");
    if (!infile.is_open()) {
        std::cerr << "Could not open input file." << std::endl;
        return 1;
    }

    std::ofstream outfile("data_events.txt");
    if (!outfile.is_open()) {
        std::cerr << "Could not open output file." << std::endl;
        return 1;
    }

    std::string line;

    while (std::getline(infile, line)) {
        std::istringstream iss(line);
        double timestamp;
        int x, y, pol;


        if (!(iss >> timestamp >> x >> y >> pol)) {
            std::cerr << "Error reading line: " << line << std::endl;
            continue;
        }

        uint64_t timestamp_bin = static_cast<uint64_t>(timestamp * 1e6);

        std::string events_data_string;

        write_binary(events_data_string, x, 15);
        write_binary(events_data_string, y, 15);
        write_binary(events_data_string, pol, 2);
        write_binary(events_data_string, timestamp_bin, 32);

        uint64_t events_data = binary_string_to_decimal(events_data_string);

        outfile << events_data << std::endl;
    }

    infile.close();
    outfile.close();

    return 0;
}
