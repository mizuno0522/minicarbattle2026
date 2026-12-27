// 深度だけを書く (色は描かない)。立体の会場の板の陰に、光の点や影を隠すため (GsVenue.AddWallMask)
Shader "Minicar/DepthMask"
{
    SubShader
    {
        Tags { "RenderType"="Transparent" "Queue"="Transparent-100" }
        Pass
        {
            ZWrite On
            ColorMask 0
CGPROGRAM
#pragma vertex vert
#pragma fragment frag
#include "UnityCG.cginc"
float4 vert (float4 v : POSITION) : SV_POSITION { return UnityObjectToClipPos(v); }
half4 frag () : SV_Target { return 0; }
ENDCG
        }
    }
}
