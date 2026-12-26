#version 330 core

in vec3 vNormal;

out vec4 FragColor;

uniform vec4 uColor;
uniform int uUseLighting;

void main()
{
    float lighting = 1.0;

    if (uUseLighting == 1)
    {
        vec3 normal = normalize(vNormal);

        vec3 lightDirection = normalize(
            vec3(-0.5, 0.7, 1.0)
        );

        float diffuse = max(
            dot(normal, lightDirection),
            0.0
        );

        float ambient = 0.22;

        lighting = ambient + diffuse * 0.78;
    }

    FragColor = vec4(
        uColor.rgb * lighting,
        uColor.a
    );
}
