#include "mainSA.hpp"
#include "simulatedAnnealing.hpp"
#include "relatorio.hpp"
#include <iostream>

int executarSA(const std::string& caminhoArquivo,
               const Instancia& instancia,
               const Solucao& solucaoInicial,
               double velocidadeDrone,
               int dronesPorEstacao) {
    const ParametrosSA parametros;
    EstatisticasSA estatisticas;

    std::cout << "\n========================================\n";
    std::cout << "    mTSP-DS: Simulated Annealing\n";
    std::cout << "========================================\n";
    std::cout << "Makespan inicial (heuristica): " << solucaoInicial.makespan << "\n";

    Solucao melhor = executarSimulatedAnnealing(instancia, solucaoInicial,
                                                dronesPorEstacao, velocidadeDrone,
                                                parametros, estatisticas);

    std::cout << "\n========================================\n";
    std::cout << "  MELHOR SOLUCAO DO SIMULATED ANNEALING\n";
    std::cout << "========================================\n";
    std::cout << "Makespan: " << melhor.makespan
              << " (" << estatisticas.iteracoes << " iteracoes)\n";

    // O relatorio espera indices de estacoes iniciados em zero.
    Solucao solucaoRelatorio = melhor;
    for (auto& atribuicao : solucaoRelatorio.atendimentoDrones) {
        --atribuicao.first;
    }
    return salvarDetalhesExecUnica(caminhoArquivo, instancia, solucaoRelatorio,
                                  velocidadeDrone, dronesPorEstacao, "resultados",
                                  solucaoInicial.makespan, false, true) ? 0 : 1;
}
