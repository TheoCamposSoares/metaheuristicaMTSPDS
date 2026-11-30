#ifndef EXEC_UNICA_HPP
#define EXEC_UNICA_HPP

#include <string>
#include <vector>

// Remove espacos nas pontas e aspas simples/duplas ao redor do caminho
std::string normalizarCaminho(std::string caminho);

// Le um inteiro de uma string, rejeitando caracteres extras
bool lerInteiro(const std::string& entrada, int& valor);

// Pergunta a velocidade do drone (0.5, 1 ou 2)
bool lerVelocidade(double& velocidade);

// Pergunta um inteiro dentre as opcoes dadas no terminal
bool lerOpcaoInteira(const std::string& pergunta,
                     const std::vector<int>& opcoes,
                     int& escolha);

// Executa a heuristica e imprime o resultado no terminal
bool executarUnica();

#endif
