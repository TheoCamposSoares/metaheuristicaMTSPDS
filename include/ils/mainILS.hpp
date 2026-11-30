#ifndef MAIN_ILS_HPP
#define MAIN_ILS_HPP

#include <string>
#include "../entidades.hpp"
#include "../leitorArquivos.hpp"

int executarILS(const std::string& caminhoArquivo,
                const Instancia& instancia,
                const Solucao& solucaoInicial,
                double velocidadeDrone,
                int dronesPorEstacao);

#endif