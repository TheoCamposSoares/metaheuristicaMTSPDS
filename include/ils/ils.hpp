#ifndef ILS_HPP
#define ILS_HPP

#include "../entidades.hpp"
#include "../leitorArquivos.hpp"
#include <chrono>
#include <random>
#include <vector>

// Iterated Local Search (ILS)
class ILS {
public:
    ILS(const Instancia& instancia, double fatorVelocidadeDrone, int dronesPorEstacao, int seed = 42);

    Solucao resolver(const Solucao& solucaoInicial, double limiteSegundos);

    long long iteracoes() const { return iteracoes_; }

private:
    // Representação interna da solução no ILS
    struct SolucaoInterna {
        std::vector<std::vector<int>> rotas;       // cliente = indice + 1, estacao = -(indice + 1)
        std::vector<int> atendimentoCliente;       // -1 = caminhão, >= 0 = índice da estação de drone
        std::vector<double> tempoOperacaoEstacao; 
        std::vector<double> tempoConclusaoRota;   
        std::vector<double> custoSecundarioRota;   // critério de desempate da rota
        double makespan = 0.0;                     
        double somaCustosSecundarios = 0.0;   
    };

    const Instancia& instancia_;
    double fatorVelocidadeDrone_;
    int dronesPorEstacao_;
    int numClientes_ = 0;
    int numEstacoes_ = 0;
    int numCaminhoes_ = 0;

    std::vector<std::vector<double>> matrizDistancias_;
    std::vector<std::vector<int>> estacoesNoAlcance_;
    std::mt19937 geradorAleatorio_;
    long long iteracoes_ = 0;
    std::chrono::steady_clock::time_point tempoInicio_;
    double limiteTempoSegundos_ = 0.0;

    // Funções auxiliares
    int obterIndiceMatriz(int no) const;
    double distanciaEntreNos(int noA, int noB) const {
        return matrizDistancias_[obterIndiceMatriz(noA)][obterIndiceMatriz(noB)];
    }
    bool tempoEsgotado() const;
    int sortearInteiro(int limiteExclusivo);
    double sortearProbabilidade();

    // Funções de avaliação
    void calcularMetricasRota(const std::vector<int>& rota, const std::vector<double>& tempoOperacaoEstacao,
                              double& tempoConclusao, double& custoSecundario) const;
    void calcularTemposEstacoes(SolucaoInterna& sol) const;
    void recomputarTodasRotas(SolucaoInterna& sol) const;
    void atualizarObjetivoGlobal(SolucaoInterna& sol) const;
    void normalizarSolucao(SolucaoInterna& sol) const;
    static bool isSolucaoMelhor(double makespan1, double soma1, double makespan2, double soma2);

    // Conversão e manipulação de nós
    SolucaoInterna converterParaInterna(const Solucao& solucaoExterna) const;
    Solucao converterParaSaida(const SolucaoInterna& sol) const;
    void inserirNaMelhorPosicao(SolucaoInterna& sol, int no) const;
    void inserirEmPosicaoAleatoria(SolucaoInterna& sol, int no);
    void removerClienteDasRotas(SolucaoInterna& sol, int indiceCliente) const;

    // Busca local (VND)
    bool avaliarEAplicarMovimento(SolucaoInterna& sol, int idxRota1, const std::vector<int>& novaRota1,
                                  int idxRota2, const std::vector<int>& novaRota2) const;
    bool buscaLocalRelocar(SolucaoInterna& sol) const;
    bool buscaLocalTrocar(SolucaoInterna& sol) const;
    bool buscaLocal2Opt(SolucaoInterna& sol) const;
    bool buscaLocalModoAtendimento(SolucaoInterna& sol) const;
    void executarBuscaLocal(SolucaoInterna& sol) const;

    // Perturbação
    SolucaoInterna perturbarSolucao(const SolucaoInterna& sol, int intensidade);
};

#endif