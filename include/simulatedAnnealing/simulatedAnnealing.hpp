#ifndef SIMULATED_ANNEALING_HPP
#define SIMULATED_ANNEALING_HPP

#include "../leitorArquivos.hpp"
#include <cstddef>

struct ParametrosSA {
    double taxaResfriamento = 0.95;
    double probabilidadeAceitacaoInicial = 0.80;
    double temperaturaFinalRelativa = 0.001;
    std::size_t amostrasTemperatura = 100;
    std::size_t iteracoesPorNo = 10;
    unsigned seed = 0;
};

struct EstatisticasSA {
    std::size_t iteracoes = 0;
    std::size_t movimentosAceitos = 0;
};

void avaliarSolucaoSimulatedAnnealing(const Instancia& instancia, Solucao& solucao,
                                      int dronesPorEstacao, double alpha);

Solucao executarSimulatedAnnealing(const Instancia& instancia, const Solucao& solucaoInicial,
                                   int dronesPorEstacao, double alpha,
                                   const ParametrosSA& parametros);
Solucao executarSimulatedAnnealing(const Instancia& instancia, const Solucao& solucaoInicial,
                                   int dronesPorEstacao, double alpha,
                                   const ParametrosSA& parametros, EstatisticasSA& estatisticas);

#endif
