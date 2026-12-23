#pragma once
// Удары упругих пар по очереди, до решения нормалей подшага. Решение нормалей видит всю цепочку шаров разом: покоящиеся шары не
// взведены на отскок и слипаются (маятник Ньютона терял на ударе больше половины энергии).
#include <dynamics/time_stepping/SoftContact.h>

namespace kp {

struct Impacts {
    Real h, bounceSpeed; // подшаг, с; удар медленнее bounceSpeed, м/с, отскока не даёт
    int sweeps;          // обходов не больше

    // Обходы по порядку контактов до затишья; затем сближение, по которому SoftContact::bounce взводит отскок, — заново.
    void propagate(StepArray<SoftContact>& contacts, StepArray<SolverBody>& states) const;

private:
    // Точка, чьи тела сойдутся за подшаг, получает импульс j = −(1 + e) v_n m. Возвращает, был ли удар. Неподвижное тело удар
    // дальше не передаёт: его пару ведёт bounce, а удар на подлёте прибавлял бы мячу высоту (мяч Зенона, +1,2 см).
    bool strike(const SoftContact& contact, StepArray<SolverBody>& states) const;
};

} // namespace kp
