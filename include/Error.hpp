/*----------------------------------------------------
 * @file   ARGLoader.hpp
 * @author P. Foggia (pfoggia\@unisa.it)
 * @author V.Carletti (vcarletti\@unisa.it)
 * @date  December, 2014 
 * @brief Error handling functions
 *--------------------------------------------------*/

 /*----------------------------------------------------
  * REVISION HISTORY
  *   $Log: error.h,v $
  *   Revision 1.2  1998/12/12 12:17:32  foggia
  *   Now supports full printf syntax
  *
  *   Revision 1.1  1998/09/16 17:35:14  foggia
  *   Initial revision
  *
  *   Revision 2.0 2017/10/21 carletti
  *   Created Error Printer Functor
  ---------------------------------------------------*/

#ifndef ERROR_H
#define ERROR_H

#include <cstdarg>
#include <cstddef>
#include <cstdio>
#include <stdexcept>
#include <string>

  /**
  * @fn error
  * @brief Formats an error message and throws std::runtime_error.
  * @details The syntax is the same as printf.
  */
inline void error(const char* msg, ...)
{
	char buf[1024];
	va_list ap;
	va_start(ap, msg);
	std::vsnprintf(buf, sizeof(buf), msg, ap);
	va_end(ap);
	throw std::runtime_error(std::string(buf));
}

inline void error(const std::string& msg)
{
	throw std::runtime_error(msg);
}

#endif
