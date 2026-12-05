#ifndef MAIN_SA_HPP
#define MAIN_SA_HPP

#include "../leitorArquivos.hpp"
#include <string>

int executarSA(const std::string& caminhoArquivo,
               const Instancia& instancia,
               const Solucao& solucaoInicial,
               double velocidadeDrone,
               int dronesPorEstacao);

#endif
