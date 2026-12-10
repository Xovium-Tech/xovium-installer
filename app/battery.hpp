#pragma once
#include "process.hpp"
#include <array>
#include <cmath>
#include <cstdio>
#include <iomanip>
#include <sstream>
#include <string>

struct BatterySettings {
    bool enabled = false;
    int chemistry = 0, cells = 4;
    double capacity = 5000, charge = 1, resistance = 0.020, cutoff = 3.2, cutoffDelay = 0.5;
    double avionics = 5, efficiency = 0.80, reference = 0, current = 0, currentDelay = 0;
    std::array<char, 1024> curve{};

    void read(std::istream& stream) {
        std::string fields, type, points;
        if (!std::getline(stream, fields) || !std::getline(stream, points) || points.size() >= curve.size()) return;
        std::istringstream input(fields);
        BatterySettings b;
        if (!(input >> b.enabled >> type >> b.cells >> b.capacity >> b.charge >> b.resistance
                    >> b.cutoff >> b.cutoffDelay >> b.avionics >> b.efficiency >> b.reference
                    >> b.current >> b.currentDelay)) return;
        b.chemistry = type == "li_ion";
        std::snprintf(b.curve.data(), b.curve.size(), "%s", points.c_str());
        *this = b;
    }

    std::string json(bool gazebo) const {
        std::ostringstream out;
        out << std::setprecision(17) << std::boolalpha
            << "{\"enabled\":" << (enabled && gazebo) << ",\"chemistry\":" << jsonString(chemistry ? "li_ion" : "lipo")
            << ",\"cells\":" << cells << ",\"capacity_mah\":" << capacity << ",\"initial_soc\":" << charge
            << ",\"resistance_ohm\":" << resistance << ",\"cutoff_cell_v\":" << cutoff
            << ",\"cutoff_delay_s\":" << cutoffDelay << ",\"avionics_w\":" << avionics
            << ",\"motor_efficiency\":" << efficiency << ",\"motor_reference_voltage_v\":" << reference
            << ",\"max_current_a\":" << current << ",\"overcurrent_delay_s\":" << currentDelay
            << ",\"ocv_curve\":" << jsonString(curve.data()) << "}";
        return out.str();
    }

    std::string summary() const {
        if (!enabled) return "Disabled";
        std::ostringstream out;
        out << cells << "S " << (chemistry ? "Li-ion" : "LiPo") << ", " << capacity
            << " mAh, " << charge * 100 << "% initial charge";
        return out.str();
    }

    std::string error() const {
        if (cells < 1 || cells > 10) return "PX4 supports 1 to 10 cells in series.";
        for (double n : {capacity, charge, resistance, cutoff, cutoffDelay, avionics, efficiency, reference, current, currentDelay})
            if (!std::isfinite(n) || n < 0) return "Enter finite, nonnegative values.";
        if (capacity / 1000 <= 0) return "Capacity must be positive.";
        if (charge > 1 || efficiency <= 0 || efficiency > 1) return "Use 0 to 100% charge and greater than 0 to 100% efficiency.";
        if (cutoff >= 4.2) return "Cutoff must be below 4.2 V per cell.";
        if (curve[0]) {
            std::istringstream values(curve.data());
            double soc = -1, volts = 0;
            std::string point;
            while (std::getline(values, point, ',')) {
                std::istringstream pair(point);
                double x, y;
                std::string extra;
                if (!(pair >> x >> y) || pair >> extra || x <= soc || (soc < 0 && x != 0) || x > 1 ||
                    y <= 0 || y > 4.2 || y < volts) return "Check the curve. Charge must increase and voltage must stay level or rise.";
                soc = x; volts = y;
            }
            if (soc != 1 || values.str().back() == ',') return "End the curve at charge 1.";
        }
        return {};
    }
};
