#pragma once
#include <cstdint>

struct USART_TypeDef {};
inline USART_TypeDef uart2, uart3;
inline USART_TypeDef* const USART2 = &uart2;
inline USART_TypeDef* const USART3 = &uart3;
