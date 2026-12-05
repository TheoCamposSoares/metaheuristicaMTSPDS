#include <iostream>
#include <string>
#include "../include/entidades.hpp"
#include "../include/leitorArquivos.hpp"
#include "../include/heuristica.hpp"
#include "../include/execUnica.hpp"
#include "../include/ils/mainILS.hpp"
#include "../include/simulatedAnnealing/mainSA.hpp"

int main() {
    std::string caminhoArquivo;
    double velocidadeDrone = 1.0;
    int dronesPorEstacao = 2;
    int algoritmo = 1;

    std::cout << "========================================\n";
    std::cout << "          mTSP-DS: Meta-heuristicas\n";
    std::cout << "========================================\n";
    std::cout << "Escolha a meta-heuristica:\n";
    std::cout << "  1 - Iterated Local Search (ILS)\n";
    std::cout << "  2 - Recozimento Simulado (Simulated Annealing)\n";

    if (!lerOpcaoInteira("Opcao: ", {1, 2}, algoritmo)) {
        algoritmo = 1;
    }

    do {
        std::cout << "Arquivo da instancia (ex.: instancias/clustered/B-n31-k5-r8.mtspds): ";
        if (!std::getline(std::cin, caminhoArquivo)) return 1;
    } while (caminhoArquivo.empty());

    if (!lerVelocidade(velocidadeDrone)) velocidadeDrone = 1.0;
    if (!lerOpcaoInteira("Quantidade de drones por estacao (1, 2 ou 3): ", {1, 2, 3}, dronesPorEstacao)) {
        dronesPorEstacao = 2;
    }

    Instancia instancia{};
    if (!lerInstancia(caminhoArquivo, instancia)) {
        std::cerr << "ERRO: Falha ao carregar ou ler o arquivo da instancia.\n";
        return 1;
    }

    // Solucao inicial (heuristica construtiva)
    Solucao inicial = executarHeuristica(instancia, dronesPorEstacao, velocidadeDrone);

    switch (algoritmo) {
        case 1:
            // Vai para mainILS
            return executarILS(caminhoArquivo, instancia, inicial, velocidadeDrone, dronesPorEstacao);
        case 2:
            return executarSA(caminhoArquivo, instancia, inicial, velocidadeDrone, dronesPorEstacao);
        default:
            return 1;
    }
}
