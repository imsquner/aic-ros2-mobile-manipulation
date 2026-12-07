#version 430
//-----------------------------------------------------------------------------
// Program Type: Vertex shader
// Language: glsl
// Created by Ogre RT Shader Generator. All rights reserved.
//-----------------------------------------------------------------------------

//-----------------------------------------------------------------------------
//                         FORWARD DECLARATIONS
//-----------------------------------------------------------------------------
void FFP_Assign(in float, out float);
void FFP_Assign(in vec4, out vec4);
void FFP_Construct(in float, in float, in float, in float, out vec4);
void FFP_Light_Directional_DiffuseSpecular(in mat4, in vec4, in mat4, in vec3, in vec3, in vec3, in vec3, in float, in vec3, in vec3, out vec3, out vec3);
void FFP_Transform(in mat4, in vec4, out vec4);

//-----------------------------------------------------------------------------
//                         GLOBAL PARAMETERS
//-----------------------------------------------------------------------------

uniform	mat4	worldviewproj_matrix;
uniform	mat4	inverse_transpose_worldview_matrix;
uniform	vec4	derived_ambient_light_colour;
uniform	vec4	surface_diffuse_colour;
uniform	vec4	surface_specular_colour;
uniform	vec4	surface_emissive_colour;
uniform	vec4	derived_scene_colour;
uniform	float	surface_shininess;
uniform	vec4	light_position_view_space0;
uniform	vec4	derived_light_diffuse1;
uniform	vec4	derived_light_specular2;
uniform	mat4	worldview_matrix;
uniform	mat4	world_texture_view_proj0;
uniform	mat4	world_texture_view_proj1;
uniform	mat4	world_texture_view_proj2;

//-----------------------------------------------------------------------------
// Function Name: main
// Function Desc: Vertex Program Entry point
//-----------------------------------------------------------------------------
in	vec4	vertex;
in	vec3	normal;
out	vec4	oColor_0;
out	vec4	oColor_1;
out	float	oTexcoord1_0;
out	vec4	oTexcoord4_1;
out	vec4	oTexcoord4_2;
out	vec4	oTexcoord4_3;
void main(void) {
	vec4	lLocalParam_0;
	vec4	lLocalParam_1;

	FFP_Transform(worldviewproj_matrix, vertex, gl_Position);

	FFP_Construct(1.0, 1.0, 1.0, 1.0, lLocalParam_0);

	FFP_Assign(lLocalParam_0, oColor_0);

	FFP_Construct(0.0, 0.0, 0.0, 0.0, lLocalParam_1);

	FFP_Assign(lLocalParam_1, oColor_1);

	FFP_Assign(derived_scene_colour, oColor_0);

	FFP_Light_Directional_DiffuseSpecular(worldview_matrix, vertex, inverse_transpose_worldview_matrix, normal, light_position_view_space0.xyz, derived_light_diffuse1.xyz, derived_light_specular2.xyz, surface_shininess, oColor_0.xyz, oColor_1.xyz, oColor_0.xyz, oColor_1.xyz);

	FFP_Assign(gl_Position.z, oTexcoord1_0);

	FFP_Transform(world_texture_view_proj0, vertex, oTexcoord4_1);

	FFP_Transform(world_texture_view_proj1, vertex, oTexcoord4_2);

	FFP_Transform(world_texture_view_proj2, vertex, oTexcoord4_3);

}

