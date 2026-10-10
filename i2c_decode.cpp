#include <iostream>
#include <fstream>
#include <sstream>
#include <vector>
#include <string>
#include <cmath>

struct Sample
{
    double scl;
    double sda;
};

int level(double v, double threshold = 1.5)
{
    return v > threshold ? 1 : 0;
}

// simple moving average filter
std::vector<Sample> filter(const std::vector<Sample>& in, int window)
{
    std::vector<Sample> out(in.size());
    for (int i = 0; i < (int)in.size(); ++i)
    {
        double scl_sum = 0, sda_sum = 0;
        int count = 0;
        for (int j = std::max(0, i - window/2); j <= std::min((int)in.size()-1, i + window/2); ++j)
        {
            scl_sum += in[j].scl;
            sda_sum += in[j].sda;
            ++count;
        }
        out[i] = { scl_sum / count, sda_sum / count };
    }
    return out;
}

int main(int argc, char* argv[])
{
    if (argc < 3)
    {
        std::cerr << "Usage: i2c_decode <input.csv> <output.csv> [filter_window=5]\n";
        return 1;
    }

    int filter_window = argc > 3 ? std::stoi(argv[3]) : 5;

    // read input
    std::ifstream fin(argv[1]);
    if (!fin) { std::cerr << "Cannot open " << argv[1] << '\n'; return 1; }

    std::vector<Sample> samples;
    std::string line;
    std::getline(fin, line); // skip header

    while (std::getline(fin, line))
    {
        std::istringstream ss(line);
        std::string tok;
        std::vector<double> vals;
        while (std::getline(ss, tok, ','))
        {
            try { vals.push_back(std::stod(tok)); }
            catch (...) {}
        }
        if (vals.size() >= 3)
            samples.push_back({ vals[1], vals[2] });
    }
    fin.close();

    std::cout << "Loaded " << samples.size() << " samples\n";

    // apply filter
    auto filt = filter(samples, filter_window);

    // decode I2C
    struct I2CTransaction
    {
        bool is_read;
        uint8_t address;
        std::vector<uint8_t> data;
        std::vector<bool> acks;
    };

    std::vector<I2CTransaction> transactions;
    I2CTransaction current;
    bool in_transaction = false;
    std::vector<int> bits;

    int prev_scl = level(filt[0].scl);
    int prev_sda = level(filt[0].sda);

    for (int i = 1; i < (int)filt.size(); ++i)
    {
        int scl = level(filt[i].scl);
        int sda = level(filt[i].sda);

        // START condition: SDA falls while SCL is high
        if (prev_scl == 1 && scl == 1 && prev_sda == 1 && sda == 0)
        {
            if (in_transaction && !bits.empty())
                transactions.push_back(current);
            current = {};
            bits.clear();
            in_transaction = true;
        }
        // STOP condition: SDA rises while SCL is high
        else if (prev_scl == 1 && scl == 1 && prev_sda == 0 && sda == 1)
        {
            if (in_transaction)
            {
                // flush remaining bits
                if (bits.size() >= 9)
                {
                    uint8_t byte = 0;
                    for (int b = 0; b < 8; ++b)
                        byte = (byte << 1) | bits[b];
                    bool ack = bits[8] == 0;
                    current.data.push_back(byte);
                    current.acks.push_back(ack);
                }
                transactions.push_back(current);
                current = {};
                bits.clear();
                in_transaction = false;
            }
        }
        // SCL rising edge: sample SDA
        else if (prev_scl == 0 && scl == 1 && in_transaction)
        {
            bits.push_back(sda);

            // every 9 bits = 1 byte + ACK
            if ((int)bits.size() == 9)
            {
                uint8_t byte = 0;
                for (int b = 0; b < 8; ++b)
                    byte = (byte << 1) | bits[b];
                bool ack = bits[8] == 0;

                if (current.data.empty())
                {
                    // first byte is address + R/W bit
                    current.address = byte >> 1;
                    current.is_read = byte & 0x01;
                    current.acks.push_back(ack);
                }
                else
                {
                    current.data.push_back(byte);
                    current.acks.push_back(ack);
                }
                bits.clear();
            }
        }

        prev_scl = scl;
        prev_sda = sda;
    }

    // flush last transaction
    if (in_transaction && !current.data.empty())
        transactions.push_back(current);

    std::cout << "Decoded " << transactions.size() << " transactions\n";

    // write output CSV
    std::ofstream fout(argv[2]);
    fout << "transaction,type,address,byte_index,value_hex,value_dec,ack\n";

    for (int t = 0; t < (int)transactions.size(); ++t)
    {
        const auto& tx = transactions[t];
        // address row
        fout << t << ','
             << (tx.is_read ? "R" : "W") << ','
             << "0x" << std::hex << (int)tx.address << std::dec << ','
             << "addr" << ','
             << "0x" << std::hex << (int)tx.address << std::dec << ','
             << (int)tx.address << ','
             << (tx.acks.empty() ? "?" : (tx.acks[0] ? "ACK" : "NACK"))
             << '\n';

        for (int d = 0; d < (int)tx.data.size(); ++d)
        {
            fout << t << ','
                 << (tx.is_read ? "R" : "W") << ','
                 << "0x" << std::hex << (int)tx.address << std::dec << ','
                 << d << ','
                 << "0x" << std::hex << (int)tx.data[d] << std::dec << ','
                 << (int)tx.data[d] << ','
                 << ((d+1) < (int)tx.acks.size() ? (tx.acks[d+1] ? "ACK" : "NACK") : "?")
                 << '\n';
        }
    }
    fout.close();

    std::cout << "Written to " << argv[2] << '\n';
    return 0;
}