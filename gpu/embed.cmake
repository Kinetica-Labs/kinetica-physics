# Текст PTX — в исходник C++: cmake -DIN=файл.ptx -DOUT=файл.cpp -DNAME=имя -P embed.cmake
file(READ ${IN} text)
file(WRITE ${OUT} "// Создано gpu/embed.cmake из ${IN}; не править.\nextern const char ${NAME}[] = R\"PTX(${text})PTX\";\n")
