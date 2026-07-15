// generated from rosidl_generator_c/resource/idl__functions.h.em
// with input from modify_variables:srv/ModifyVariables.idl
// generated code does not contain a copyright notice

#ifndef MODIFY_VARIABLES__SRV__DETAIL__MODIFY_VARIABLES__FUNCTIONS_H_
#define MODIFY_VARIABLES__SRV__DETAIL__MODIFY_VARIABLES__FUNCTIONS_H_

#ifdef __cplusplus
extern "C"
{
#endif

#include <stdbool.h>
#include <stdlib.h>

#include "rosidl_runtime_c/visibility_control.h"
#include "modify_variables/msg/rosidl_generator_c__visibility_control.h"

#include "modify_variables/srv/detail/modify_variables__struct.h"

/// Initialize srv/ModifyVariables message.
/**
 * If the init function is called twice for the same message without
 * calling fini inbetween previously allocated memory will be leaked.
 * \param[in,out] msg The previously allocated message pointer.
 * Fields without a default value will not be initialized by this function.
 * You might want to call memset(msg, 0, sizeof(
 * modify_variables__srv__ModifyVariables_Request
 * )) before or use
 * modify_variables__srv__ModifyVariables_Request__create()
 * to allocate and initialize the message.
 * \return true if initialization was successful, otherwise false
 */
ROSIDL_GENERATOR_C_PUBLIC_modify_variables
bool
modify_variables__srv__ModifyVariables_Request__init(modify_variables__srv__ModifyVariables_Request * msg);

/// Finalize srv/ModifyVariables message.
/**
 * \param[in,out] msg The allocated message pointer.
 */
ROSIDL_GENERATOR_C_PUBLIC_modify_variables
void
modify_variables__srv__ModifyVariables_Request__fini(modify_variables__srv__ModifyVariables_Request * msg);

/// Create srv/ModifyVariables message.
/**
 * It allocates the memory for the message, sets the memory to zero, and
 * calls
 * modify_variables__srv__ModifyVariables_Request__init().
 * \return The pointer to the initialized message if successful,
 * otherwise NULL
 */
ROSIDL_GENERATOR_C_PUBLIC_modify_variables
modify_variables__srv__ModifyVariables_Request *
modify_variables__srv__ModifyVariables_Request__create();

/// Destroy srv/ModifyVariables message.
/**
 * It calls
 * modify_variables__srv__ModifyVariables_Request__fini()
 * and frees the memory of the message.
 * \param[in,out] msg The allocated message pointer.
 */
ROSIDL_GENERATOR_C_PUBLIC_modify_variables
void
modify_variables__srv__ModifyVariables_Request__destroy(modify_variables__srv__ModifyVariables_Request * msg);

/// Check for srv/ModifyVariables message equality.
/**
 * \param[in] lhs The message on the left hand size of the equality operator.
 * \param[in] rhs The message on the right hand size of the equality operator.
 * \return true if messages are equal, otherwise false.
 */
ROSIDL_GENERATOR_C_PUBLIC_modify_variables
bool
modify_variables__srv__ModifyVariables_Request__are_equal(const modify_variables__srv__ModifyVariables_Request * lhs, const modify_variables__srv__ModifyVariables_Request * rhs);

/// Copy a srv/ModifyVariables message.
/**
 * This functions performs a deep copy, as opposed to the shallow copy that
 * plain assignment yields.
 *
 * \param[in] input The source message pointer.
 * \param[out] output The target message pointer, which must
 *   have been initialized before calling this function.
 * \return true if successful, or false if either pointer is null
 *   or memory allocation fails.
 */
ROSIDL_GENERATOR_C_PUBLIC_modify_variables
bool
modify_variables__srv__ModifyVariables_Request__copy(
  const modify_variables__srv__ModifyVariables_Request * input,
  modify_variables__srv__ModifyVariables_Request * output);

/// Initialize array of srv/ModifyVariables messages.
/**
 * It allocates the memory for the number of elements and calls
 * modify_variables__srv__ModifyVariables_Request__init()
 * for each element of the array.
 * \param[in,out] array The allocated array pointer.
 * \param[in] size The size / capacity of the array.
 * \return true if initialization was successful, otherwise false
 * If the array pointer is valid and the size is zero it is guaranteed
 # to return true.
 */
ROSIDL_GENERATOR_C_PUBLIC_modify_variables
bool
modify_variables__srv__ModifyVariables_Request__Sequence__init(modify_variables__srv__ModifyVariables_Request__Sequence * array, size_t size);

/// Finalize array of srv/ModifyVariables messages.
/**
 * It calls
 * modify_variables__srv__ModifyVariables_Request__fini()
 * for each element of the array and frees the memory for the number of
 * elements.
 * \param[in,out] array The initialized array pointer.
 */
ROSIDL_GENERATOR_C_PUBLIC_modify_variables
void
modify_variables__srv__ModifyVariables_Request__Sequence__fini(modify_variables__srv__ModifyVariables_Request__Sequence * array);

/// Create array of srv/ModifyVariables messages.
/**
 * It allocates the memory for the array and calls
 * modify_variables__srv__ModifyVariables_Request__Sequence__init().
 * \param[in] size The size / capacity of the array.
 * \return The pointer to the initialized array if successful, otherwise NULL
 */
ROSIDL_GENERATOR_C_PUBLIC_modify_variables
modify_variables__srv__ModifyVariables_Request__Sequence *
modify_variables__srv__ModifyVariables_Request__Sequence__create(size_t size);

/// Destroy array of srv/ModifyVariables messages.
/**
 * It calls
 * modify_variables__srv__ModifyVariables_Request__Sequence__fini()
 * on the array,
 * and frees the memory of the array.
 * \param[in,out] array The initialized array pointer.
 */
ROSIDL_GENERATOR_C_PUBLIC_modify_variables
void
modify_variables__srv__ModifyVariables_Request__Sequence__destroy(modify_variables__srv__ModifyVariables_Request__Sequence * array);

/// Check for srv/ModifyVariables message array equality.
/**
 * \param[in] lhs The message array on the left hand size of the equality operator.
 * \param[in] rhs The message array on the right hand size of the equality operator.
 * \return true if message arrays are equal in size and content, otherwise false.
 */
ROSIDL_GENERATOR_C_PUBLIC_modify_variables
bool
modify_variables__srv__ModifyVariables_Request__Sequence__are_equal(const modify_variables__srv__ModifyVariables_Request__Sequence * lhs, const modify_variables__srv__ModifyVariables_Request__Sequence * rhs);

/// Copy an array of srv/ModifyVariables messages.
/**
 * This functions performs a deep copy, as opposed to the shallow copy that
 * plain assignment yields.
 *
 * \param[in] input The source array pointer.
 * \param[out] output The target array pointer, which must
 *   have been initialized before calling this function.
 * \return true if successful, or false if either pointer
 *   is null or memory allocation fails.
 */
ROSIDL_GENERATOR_C_PUBLIC_modify_variables
bool
modify_variables__srv__ModifyVariables_Request__Sequence__copy(
  const modify_variables__srv__ModifyVariables_Request__Sequence * input,
  modify_variables__srv__ModifyVariables_Request__Sequence * output);

/// Initialize srv/ModifyVariables message.
/**
 * If the init function is called twice for the same message without
 * calling fini inbetween previously allocated memory will be leaked.
 * \param[in,out] msg The previously allocated message pointer.
 * Fields without a default value will not be initialized by this function.
 * You might want to call memset(msg, 0, sizeof(
 * modify_variables__srv__ModifyVariables_Response
 * )) before or use
 * modify_variables__srv__ModifyVariables_Response__create()
 * to allocate and initialize the message.
 * \return true if initialization was successful, otherwise false
 */
ROSIDL_GENERATOR_C_PUBLIC_modify_variables
bool
modify_variables__srv__ModifyVariables_Response__init(modify_variables__srv__ModifyVariables_Response * msg);

/// Finalize srv/ModifyVariables message.
/**
 * \param[in,out] msg The allocated message pointer.
 */
ROSIDL_GENERATOR_C_PUBLIC_modify_variables
void
modify_variables__srv__ModifyVariables_Response__fini(modify_variables__srv__ModifyVariables_Response * msg);

/// Create srv/ModifyVariables message.
/**
 * It allocates the memory for the message, sets the memory to zero, and
 * calls
 * modify_variables__srv__ModifyVariables_Response__init().
 * \return The pointer to the initialized message if successful,
 * otherwise NULL
 */
ROSIDL_GENERATOR_C_PUBLIC_modify_variables
modify_variables__srv__ModifyVariables_Response *
modify_variables__srv__ModifyVariables_Response__create();

/// Destroy srv/ModifyVariables message.
/**
 * It calls
 * modify_variables__srv__ModifyVariables_Response__fini()
 * and frees the memory of the message.
 * \param[in,out] msg The allocated message pointer.
 */
ROSIDL_GENERATOR_C_PUBLIC_modify_variables
void
modify_variables__srv__ModifyVariables_Response__destroy(modify_variables__srv__ModifyVariables_Response * msg);

/// Check for srv/ModifyVariables message equality.
/**
 * \param[in] lhs The message on the left hand size of the equality operator.
 * \param[in] rhs The message on the right hand size of the equality operator.
 * \return true if messages are equal, otherwise false.
 */
ROSIDL_GENERATOR_C_PUBLIC_modify_variables
bool
modify_variables__srv__ModifyVariables_Response__are_equal(const modify_variables__srv__ModifyVariables_Response * lhs, const modify_variables__srv__ModifyVariables_Response * rhs);

/// Copy a srv/ModifyVariables message.
/**
 * This functions performs a deep copy, as opposed to the shallow copy that
 * plain assignment yields.
 *
 * \param[in] input The source message pointer.
 * \param[out] output The target message pointer, which must
 *   have been initialized before calling this function.
 * \return true if successful, or false if either pointer is null
 *   or memory allocation fails.
 */
ROSIDL_GENERATOR_C_PUBLIC_modify_variables
bool
modify_variables__srv__ModifyVariables_Response__copy(
  const modify_variables__srv__ModifyVariables_Response * input,
  modify_variables__srv__ModifyVariables_Response * output);

/// Initialize array of srv/ModifyVariables messages.
/**
 * It allocates the memory for the number of elements and calls
 * modify_variables__srv__ModifyVariables_Response__init()
 * for each element of the array.
 * \param[in,out] array The allocated array pointer.
 * \param[in] size The size / capacity of the array.
 * \return true if initialization was successful, otherwise false
 * If the array pointer is valid and the size is zero it is guaranteed
 # to return true.
 */
ROSIDL_GENERATOR_C_PUBLIC_modify_variables
bool
modify_variables__srv__ModifyVariables_Response__Sequence__init(modify_variables__srv__ModifyVariables_Response__Sequence * array, size_t size);

/// Finalize array of srv/ModifyVariables messages.
/**
 * It calls
 * modify_variables__srv__ModifyVariables_Response__fini()
 * for each element of the array and frees the memory for the number of
 * elements.
 * \param[in,out] array The initialized array pointer.
 */
ROSIDL_GENERATOR_C_PUBLIC_modify_variables
void
modify_variables__srv__ModifyVariables_Response__Sequence__fini(modify_variables__srv__ModifyVariables_Response__Sequence * array);

/// Create array of srv/ModifyVariables messages.
/**
 * It allocates the memory for the array and calls
 * modify_variables__srv__ModifyVariables_Response__Sequence__init().
 * \param[in] size The size / capacity of the array.
 * \return The pointer to the initialized array if successful, otherwise NULL
 */
ROSIDL_GENERATOR_C_PUBLIC_modify_variables
modify_variables__srv__ModifyVariables_Response__Sequence *
modify_variables__srv__ModifyVariables_Response__Sequence__create(size_t size);

/// Destroy array of srv/ModifyVariables messages.
/**
 * It calls
 * modify_variables__srv__ModifyVariables_Response__Sequence__fini()
 * on the array,
 * and frees the memory of the array.
 * \param[in,out] array The initialized array pointer.
 */
ROSIDL_GENERATOR_C_PUBLIC_modify_variables
void
modify_variables__srv__ModifyVariables_Response__Sequence__destroy(modify_variables__srv__ModifyVariables_Response__Sequence * array);

/// Check for srv/ModifyVariables message array equality.
/**
 * \param[in] lhs The message array on the left hand size of the equality operator.
 * \param[in] rhs The message array on the right hand size of the equality operator.
 * \return true if message arrays are equal in size and content, otherwise false.
 */
ROSIDL_GENERATOR_C_PUBLIC_modify_variables
bool
modify_variables__srv__ModifyVariables_Response__Sequence__are_equal(const modify_variables__srv__ModifyVariables_Response__Sequence * lhs, const modify_variables__srv__ModifyVariables_Response__Sequence * rhs);

/// Copy an array of srv/ModifyVariables messages.
/**
 * This functions performs a deep copy, as opposed to the shallow copy that
 * plain assignment yields.
 *
 * \param[in] input The source array pointer.
 * \param[out] output The target array pointer, which must
 *   have been initialized before calling this function.
 * \return true if successful, or false if either pointer
 *   is null or memory allocation fails.
 */
ROSIDL_GENERATOR_C_PUBLIC_modify_variables
bool
modify_variables__srv__ModifyVariables_Response__Sequence__copy(
  const modify_variables__srv__ModifyVariables_Response__Sequence * input,
  modify_variables__srv__ModifyVariables_Response__Sequence * output);

#ifdef __cplusplus
}
#endif

#endif  // MODIFY_VARIABLES__SRV__DETAIL__MODIFY_VARIABLES__FUNCTIONS_H_
