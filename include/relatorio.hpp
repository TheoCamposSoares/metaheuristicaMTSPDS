#ifndef RELATORIO_HPP
#define RELATORIO_HPP

#include "entidades.hpp"
#include "leitorArquivos.hpp"
#include <string>

// Gera o relatorio de uma execucao
bool salvarDetalhesExecUnica(const std::string& caminhoArquivoInstancia,
                             const Instancia& instancia,
                             const Solucao& solucao,
                             double velocidadeDrone,
                             int dronesPorEstacao,
                             const std::string& pastaSaida = "resultados",
                             double upperBoundInicial = -1.0,
                             bool timeoutAtingido = false, // timeoutAtingido = true coloca aviso de limite de tempo no final
                             bool metodoMetaHeuristico = 0 // 0 = ILS, 1 = simulated annealinng
                            );

#endif