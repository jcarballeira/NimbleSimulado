// generated from rosidl_generator_c/resource/idl__struct.h.em
// with input from modify_variables:srv/ModifyVariables.idl
// generated code does not contain a copyright notice

#ifndef MODIFY_VARIABLES__SRV__DETAIL__MODIFY_VARIABLES__STRUCT_H_
#define MODIFY_VARIABLES__SRV__DETAIL__MODIFY_VARIABLES__STRUCT_H_

#ifdef __cplusplus
extern "C"
{
#endif

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>


// Constants defined in the message

/// Struct defined in srv/ModifyVariables in the package modify_variables.
typedef struct modify_variables__srv__ModifyVariables_Request
{
  /// identified the variable to modify
  uint8_t input_string[8];
  /// array Containign the new gains
  float input_array[8];
} modify_variables__srv__ModifyVariables_Request;

// Struct for a sequence of modify_variables__srv__ModifyVariables_Request.
typedef struct modify_variables__srv__ModifyVariables_Request__Sequence
{
  modify_variables__srv__ModifyVariables_Request * data;
  /// The number of valid items in data
  size_t size;
  /// The number of allocated items in data
  size_t capacity;
} modify_variables__srv__ModifyVariables_Request__Sequence;


// Constants defined in the message

/// Struct defined in srv/ModifyVariables in the package modify_variables.
typedef struct modify_variables__srv__ModifyVariables_Response
{
  /// reply when over
  uint8_t output_string[4];
} modify_variables__srv__ModifyVariables_Response;

// Struct for a sequence of modify_variables__srv__ModifyVariables_Response.
typedef struct modify_variables__srv__ModifyVariables_Response__Sequence
{
  modify_variables__srv__ModifyVariables_Response * data;
  /// The number of valid items in data
  size_t size;
  /// The number of allocated items in data
  size_t capacity;
} modify_variables__srv__ModifyVariables_Response__Sequence;

#ifdef __cplusplus
}
#endif

#endif  // MODIFY_VARIABLES__SRV__DETAIL__MODIFY_VARIABLES__STRUCT_H_
