#version 430
//-----------------------------------------------------------------------------
// Program Type: Fragment shader
// Language: glsl
// Created by Ogre RT Shader Generator. All rights reserved.
//-----------------------------------------------------------------------------

//-----------------------------------------------------------------------------
//                         FORWARD DECLARATIONS
//-----------------------------------------------------------------------------
void FFP_Add(in vec3, in vec3, out vec3);
void FFP_Assign(in vec4, out vec4);
void SGX_ApplyShadowFactor_Diffuse(in vec4, in vec4, in float, out vec4);
void SGX_ComputeShadowFactor_PSSM3(in float, in vec4, in vec4, in vec4, in vec4, in sampler2DShadow, in sampler2DShadow, in sampler2DShadow, in vec4, in vec4, in vec4, out float);
void SGX_ModulateScalar(in float, in vec4, out vec4);

//-----------------------------------------------------------------------------
//                         GLOBAL PARAMETERS
//-----------------------------------------------------------------------------

uniform	vec4	pssm_split_points0;
uniform	vec4	derived_scene_colour;
uniform	sampler2DShadow	shadow_map0;
uniform	vec4	inv_shadow_texture_size1;
uniform	sampler2DShadow	shadow_map1;
uniform	vec4	inv_shadow_texture_size2;
uniform	sampler2DShadow	shadow_map2;
uniform	vec4	inv_shadow_texture_size3;

//-----------------------------------------------------------------------------
// Function Name: main
// Function Desc: Pixel Program Entry point
//-----------------------------------------------------------------------------
in	vec4	oColor_0;
in	vec4	oColor_1;
in	float	oTexcoord1_0;
in	vec4	oTexcoord4_1;
in	vec4	oTexcoord4_2;
in	vec4	oTexcoord4_3;
out vec4 fragColour;
void main(void) {
	float	lShadowFactor;

	FFP_Assign(oColor_0, fragColour);

	SGX_ComputeShadowFactor_PSSM3(oTexcoord1_0, pssm_split_points0, oTexcoord4_1, oTexcoord4_2, oTexcoord4_3, shadow_map0, shadow_map1, shadow_map2, inv_shadow_texture_size1, inv_shadow_texture_size2, inv_shadow_texture_size3, lShadowFactor);

	vec4 local_iColor_0 = oColor_0;

	SGX_ApplyShadowFactor_Diffuse(derived_scene_colour, oColor_0, lShadowFactor, local_iColor_0);

	vec4 local_iColor_1 = oColor_1;

	SGX_ModulateScalar(lShadowFactor, oColor_1, local_iColor_1);

	FFP_Assign(local_iColor_0, fragColour);

	FFP_Add(fragColour.xyz, local_iColor_1.xyz, fragColour.xyz);

}

