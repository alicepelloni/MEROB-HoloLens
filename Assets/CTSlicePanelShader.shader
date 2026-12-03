
Shader "MEROB/CTSlicePanel"
{
    Properties
    {
        _MainTex ("UI Texture", 2D) = "white" {}
        _DataTex ("Volume Data", 3D) = "" {}
        _TFTex ("Transfer Function", 2D) = "white" {}
    }

    SubShader
    {
        Tags
        {
            "Queue" = "Transparent"
            "RenderType" = "Transparent"
            "IgnoreProjector" = "True"
        }

        Cull Off
        ZWrite Off
        ZTest [unity_GUIZTestMode]
        Blend SrcAlpha OneMinusSrcAlpha

        Pass
        {
            CGPROGRAM

            #pragma vertex vert
            #pragma fragment frag

            #include "UnityCG.cginc"

            struct appdata
            {
                UNITY_VERTEX_INPUT_INSTANCE_ID
                float4 vertex : POSITION;
                float2 uv : TEXCOORD0;
            };

            struct v2f
            {
                UNITY_VERTEX_OUTPUT_STEREO
                float4 vertex : SV_POSITION;
                float3 volumeCoord : TEXCOORD0;
            };

            sampler3D _DataTex;
            sampler2D _TFTex;

            float4x4 _PlaneToVolume;

            v2f vert(appdata v)
            {
                v2f o;

                UNITY_SETUP_INSTANCE_ID(v);
                UNITY_INITIALIZE_VERTEX_OUTPUT_STEREO(o);

                // Display the result on the UI rectangle.
                o.vertex = UnityObjectToClipPos(v.vertex);

                // Reproduce MingRay's UV-to-plane mapping.
                float2 uvMod = float2(
                    (0.5 - v.uv.x) * 10.0,
                    (0.5 - v.uv.y) * 10.0
                );

                float4 planePoint = float4(
                    uvMod.x,
                    0.0,
                    uvMod.y,
                    1.0
                );

                float3 localVolumePoint =
                    mul(_PlaneToVolume, planePoint).xyz;

                o.volumeCoord =
                    localVolumePoint + float3(0.5, 0.5, 0.5);

                return o;
            }

            fixed4 frag(v2f i) : SV_Target
            {
                float3 p = i.volumeCoord;

                // Outside the CT volume.
                if (any(p < 0.0) || any(p > 1.0))
                {
                    return fixed4(0, 0, 0, 1);
                }

                // Sample the original MingRay CT data.
                float density = tex3D(_DataTex, p).r;

                // Use MingRay's transfer function.
                fixed4 col = tex2D(
                    _TFTex,
                    float2(density, 0.0)
                );

                col.a = 1.0;
                return col;
            }

            ENDCG
        }
    }
}
