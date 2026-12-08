#pragma once
// Видеокарта с загруженным модулем ядер: контекст, запуск ядра, массивы в памяти карты.

#include "CudaDriver.h"

#include <string>
#include <type_traits>
#include <vector>

namespace kp::gpu {

class Device {
public:
    // Первая карта машины и модуль из текста PTX; ошибка компиляции PTX драйвером — в исключении.
    explicit Device(const char* ptx);
    ~Device();
    Device(const Device&) = delete;
    Device& operator=(const Device&) = delete;

    std::string name() const;
    int multiprocessors() const;
    Function function(const char* name) const;
    // Ресурсы ядра на нить после перевода PTX драйвером: регистров и байт локальной памяти (она — в памяти карты).
    int registers(Function kernel) const;
    int localBytes(Function kernel) const;
    // Ядро на count нитей группами по threads; arguments — адреса аргументов, как ждёт cuLaunchKernel.
    void launch(Function kernel, int count, void** arguments, int threads = 128) const;
    void synchronize() const;
    const CudaDriver& driver() const { return cuda_; }

private:
    const CudaDriver& cuda_;
    DeviceHandle device_ = 0;
    Context context_ = nullptr;
    Module module_ = nullptr;
};

// Массив простых данных в памяти карты. Копирование — байт в байт, поэтому раскладка T на CPU и на карте
// обязана совпадать (проверка — ядро layout в gpu/kernels/Motion.cu).
template <class T> class DeviceArray {
    static_assert(std::is_trivially_copyable_v<T>, "на карту копируются только простые данные");

public:
    DeviceArray(const Device& device, size_t count) : cuda_(device.driver()), count_(count) {
        cuda_.check(cuda_.memAlloc(&address_, bytes()), "cuMemAlloc");
    }
    ~DeviceArray() { cuda_.memFree(address_); }
    DeviceArray(const DeviceArray&) = delete;
    DeviceArray& operator=(const DeviceArray&) = delete;

    void upload(const std::vector<T>& from) { cuda_.check(cuda_.memcpyHtoD(address_, from.data(), bytes()), "cuMemcpyHtoD"); }
    void download(std::vector<T>& to) const { to.resize(count_), cuda_.check(cuda_.memcpyDtoH(to.data(), address_, bytes()), "cuMemcpyDtoH"); }
    // Только первые count чисел: массивы на карте берутся с запасом, а нужна их начальная часть.
    void upload(const std::vector<T>& from, size_t count) { cuda_.check(cuda_.memcpyHtoD(address_, from.data(), count * sizeof(T)), "cuMemcpyHtoD"); }
    void download(std::vector<T>& to, size_t count) const { to.resize(count), cuda_.check(cuda_.memcpyDtoH(to.data(), address_, count * sizeof(T)), "cuMemcpyDtoH"); }
    // Часть массива: count чисел с места first — правка одной записи без пересылки всех.
    void upload(const T* from, size_t first, size_t count) { cuda_.check(cuda_.memcpyHtoD(address_ + first * sizeof(T), from, count * sizeof(T)), "cuMemcpyHtoD"); }
    // Одно число с места index — без пересылки массива.
    T at(size_t index) const {
        T value;
        cuda_.check(cuda_.memcpyDtoH(&value, address_ + index * sizeof(T), sizeof(T)), "cuMemcpyDtoH");
        return value;
    }
    // Больше мест (count не меньше прежнего) с теми же числами в начале; хвост — как у нового массива. Поле адреса то же, поэтому
    // аргументы ядер (argument) остаются годными.
    void grow(size_t count) {
        Address bigger = 0;
        cuda_.check(cuda_.memAlloc(&bigger, count * sizeof(T)), "cuMemAlloc");
        cuda_.check(cuda_.memcpyDtoD(bigger, address_, bytes()), "cuMemcpyDtoD");
        cuda_.memFree(address_), address_ = bigger, count_ = count;
    }
    // Аргумент ядра: адрес поля, в котором лежит адрес массива.
    void* argument() { return &address_; }
    // Адрес массива на карте указателем — для полей структуры-аргумента ядра (HullArrays, RigidArrays); на CPU по нему не
    // читать. As — тип элемента так, как его видит модуль ядер (у модуля float он другой, а адрес тот же).
    template <class As = T> As* pointer() const { return reinterpret_cast<As*>(address_); }
    Address address() const { return address_; }
    size_t bytes() const { return count_ * sizeof(T); }

private:
    const CudaDriver& cuda_;
    Address address_ = 0;
    size_t count_;
};

} // namespace kp::gpu
