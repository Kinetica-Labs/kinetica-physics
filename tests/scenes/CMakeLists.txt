# Проверки сценами: мир считается секундами, и ответ сверяется с точным решением, законом сохранения или эталоном.
foreach(check StateHash StepModes GripLimit ObliqueGrip SlipToRoll BucketDrags RobotDeterminism CollisionContract CaseTable)
  string(REGEX REPLACE "([a-z])([A-Z])" "\\1-\\2" name ${check})
  string(TOLOWER ${name} name)
  add_executable(${name} ${check}.cpp)
  target_link_libraries(${name} PRIVATE kinetica-physics kinetica-scenes)
  target_compile_options(${name} PRIVATE -Wall -Wextra)
endforeach()

# Состояние сцен через 60 кадров обязано совпасть с эталоном до бита: у любого компилятора и числа потоков.
foreach(step exact realtime)
  add_test(NAME state-hash-${step} COMMAND state-hash ${step} ${PROJECT_SOURCE_DIR}/tests/data/state-hash-${step}.txt)
endforeach()
add_test(NAME robot-determinism COMMAND robot-determinism)

add_test(NAME step-modes COMMAND step-modes)               # каждая сцена основным шагом: вердикт и разрыв сочленений
add_test(NAME collision-contract COMMAND collision-contract) # площадка касания всех пар форм против точной
add_test(NAME slip-to-roll COMMAND slip-to-roll)           # скользящий шар начинает катиться
add_test(NAME oblique-grip COMMAND oblique-grip)           # шар, зажатый наискось
add_test(NAME bucket-drags COMMAND bucket-drags)           # ведро тянут из ведра через край
foreach(mode exact realtime32 islands island-joints)       # захват куба на пределе трения
  add_test(NAME grip-limit-${mode} COMMAND grip-limit ${mode})
endforeach()
add_test(NAME case-table COMMAND case-table)                 # 7 425 случаев касания двух тел точным шагом, около минуты
