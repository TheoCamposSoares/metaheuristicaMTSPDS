#include <iostream>
#include "../../include/ils/mainILS.hpp"
#include "../../include/ils/ils.hpp"
#include "../../include/relatorio.hpp"

int executarILS(const std::string& caminhoArquivo,
                const Instancia& instancia,
                const Solucao& solucaoInicial,
                double velocidadeDrone,
                int dronesPorEstacao) {
    const double limiteSegundos = 60.0; // tempo do ILS
    const unsigned semente = 42;        // semente da aleatoriedade

    std::cout << "\n========================================\n";
    std::cout << "    mTSP-DS: Iterated Local Search\n";
    std::cout << "========================================\n";
    std::cout << "Makespan inicial (heuristica): " << solucaoInicial.makespan << "\n";

    ILS ils(instancia, velocidadeDrone, dronesPorEstacao, semente);
    Solucao melhor = ils.resolver(solucaoInicial, limiteSegundos);

    std::cout << "\n========================================\n";
    std::cout << "  MELHOR SOLUCAO DO ILS\n";
    std::cout << "========================================\n";
    std::cout << "Makespan: " << melhor.makespan
              << " (" << ils.iteracoes() << " iteracoes)\n";
    
    
    salvarDetalhesExecUnica(caminhoArquivo, instancia, melhor, velocidadeDrone,
                            dronesPorEstacao, "resultados", solucaoInicial.makespan, false, 0);
    return 0;
}