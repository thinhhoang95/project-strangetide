// Toolchain check for the optional sparse-NLP backend: CasADi builds a small
// constrained problem with Opti and Ipopt (MUMPS) solves it. Exit code 0 only
// if the Ipopt plugin loads and converges to the known optimum.

#include <casadi/casadi.hpp>

#include <cmath>
#include <iostream>

int main() {
    using namespace casadi;
    try {
        Opti opti;
        const MX x = opti.variable(2);
        opti.minimize(pow(1 - x(0), 2) + 100 * pow(x(1) - x(0) * x(0), 2));  // Rosenbrock
        opti.subject_to(x(0) + x(1) <= 10);
        opti.set_initial(x, std::vector<double>{-1.0, 1.0});
        opti.solver("ipopt", Dict{{"print_time", false}}, Dict{{"print_level", 0}, {"sb", "yes"}});
        const OptiSol sol = opti.solve();
        const std::vector<double> v = static_cast<std::vector<double>>(sol.value(x));
        const bool ok = std::abs(v[0] - 1.0) < 1e-6 && std::abs(v[1] - 1.0) < 1e-6;
        std::cout << "CasADi " << CasadiMeta::version() << ", Ipopt solution [" << v[0] << ", " << v[1] << "] "
                  << (ok ? "ok" : "WRONG") << "\n";
        return ok ? 0 : 1;
    } catch (const std::exception& e) {
        std::cerr << "CasADi/Ipopt smoke test failed: " << e.what() << "\n";
        return 2;
    }
}
