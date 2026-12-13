/**
 * @file audio_resampler.cpp
 * @brief Stage 2 isolated 16-tap Kaiser-windowed polyphase sinc FIR kernel,
 * PI loop, and 2-stage Feedback host auto-detection.
 */

#include "audio_resampler.hpp"

#include <cstring>

AudioResampler::DebugState gAsrcDbg{};

namespace AudioResampler {

namespace Kernel {
namespace {
// 16-tap Kaiser-windowed polyphase sinc FIR (beta = 8.5, 64 phases + endpoint).
// Exact Kronecker delta at phase 0 (k=7) and phase 64 (k=8); DC unity normalized.
// Total Flash footprint: 65 x 16 x 4 = 4,160 bytes.
constexpr size_t FirPhases{64U};
alignas(4) constexpr float FirTable[FirPhases + 1U][TapCount] = {
    { 0.0f,  0.0f,  0.0f,  0.0f,  0.0f,  0.0f,  0.0f, +1.00000000e+00f,  0.0f,  0.0f,  0.0f,  0.0f,  0.0f,  0.0f,  0.0f,  0.0f}, // phase  0 (mu = 0/64)
    {-3.96374744e-05f, +1.78165006e-04f, -5.42070367e-04f, +1.32993609e-03f, -2.87861377e-03f, +5.99118555e-03f, -1.44167822e-02f, +9.99585867e-01f, +1.49329808e-02f, -6.13462273e-03f, +2.94548413e-03f, -1.36446045e-03f, +5.58992149e-04f, -1.85310128e-04f, +4.19432909e-05f, -3.06882043e-06f}, // phase  1 (mu = 1/64)
    {-7.69478138e-05f, +3.48926202e-04f, -1.06623978e-03f, +2.62272870e-03f, -5.68456529e-03f, +1.18277026e-02f, -2.83055957e-02f, +9.98338461e-01f, +3.03693358e-02f, -1.24008488e-02f, +5.95174357e-03f, -2.76066712e-03f, +1.13384926e-03f, -3.77474702e-04f, +8.61614099e-05f, -6.56715974e-06f}, // phase  2 (mu = 2/64)
    {-1.11918824e-04f, +5.12055587e-04f, -1.57160452e-03f, +3.87591450e-03f, -8.41235928e-03f, +1.74988993e-02f, -4.16556597e-02f, +9.96259749e-01f, +4.62951139e-02f, -1.87862236e-02f, +9.01237037e-03f, -4.18567751e-03f, +1.72343454e-03f, -5.76169754e-04f, +1.32613146e-04f, -1.05085546e-05f}, // phase  3 (mu = 3/64)
    {-1.44547332e-04f, +6.67356711e-04f, -2.05733976e-03f, +5.08719590e-03f, -1.10568209e-02f, +2.29947548e-02f, -5.44572733e-02f, +9.93352950e-01f, +6.26953319e-02f, -2.52777170e-02f, +1.21206734e-02f, -5.63639915e-03f, +2.32653529e-03f, -7.81039125e-04f, +1.81246971e-04f, -1.49049147e-05f}, // phase  4 (mu = 4/64)
    {-1.74838744e-04f, +8.14664003e-04f, -2.52269953e-03f, +6.25444390e-03f, -1.36131020e-02f, +2.83058882e-02f, -6.67018220e-02f, +9.89622712e-01f, +7.95539916e-02f, -3.18617523e-02f, +1.52696865e-02f, -7.10959127e-03f, +2.94186431e-03f, -9.91694280e-04f, +2.32000850e-04f, -1.97663721e-05f}, // phase  5 (mu = 5/64)
    {-2.02806768e-04f, +9.53842304e-04f, -2.96701747e-03f, +7.37569900e-03f, -1.60766877e-02f, +3.34235653e-02f, -7.83817843e-02f, +9.85074937e-01f, +9.68541056e-02f, -3.85242142e-02f, +1.84521824e-02f, -8.60187225e-03f, +3.56806233e-03f, -1.20771455e-03f, +2.84801907e-04f, -2.51011297e-05f}, // phase  6 (mu = 6/64)
    {-2.28472913e-04f, +1.08478637e-03f, -3.38970567e-03f, +8.44917353e-03f, -1.84433982e-02f, +3.83397005e-02f, -8.94907415e-02f, +9.79716778e-01f, +1.14577726e-01f, -4.52504791e-02f, +2.16606874e-02f, -1.01097273e-02f, +4.20369860e-03f, -1.42864732e-03f, +3.39566352e-04f, -3.09153111e-05f}, // phase  7 (mu = 7/64)
    {-2.51866062e-04f, +1.20741990e-03f, -3.79025401e-03f, +9.47325118e-03f, -2.07093973e-02f, +4.30468805e-02f, -1.00023352e-01f, +9.73556578e-01f, +1.32705942e-01f, -5.20254299e-02f, +2.48874929e-02f, -1.16295088e-02f, +4.84727370e-03f, -1.65400840e-03f, +3.96199175e-04f, -3.72128088e-05f}, // phase  8 (mu = 8/64)
    {-2.73022131e-04f, +1.32169528e-03f, -4.16823104e-03f, +1.04464898e-02f, -2.28711907e-02f, +4.75383438e-02f, -1.09975383e-01f, +9.66604114e-01f, +1.51218936e-01f, -5.88334873e-02f, +2.81246677e-02f, -1.31574506e-02f, +5.49722370e-03f, -1.88328268e-03f, +4.54594148e-04f, -4.39951546e-05f}, // phase  9 (mu = 9/64)
    {-2.91983539e-04f, +1.42759201e-03f, -4.52328008e-03f, +1.13676162e-02f, -2.49256250e-02f, +5.18080033e-02f, -1.19343676e-01f, +9.58870232e-01f, +1.70095995e-01f, -6.56586364e-02f, +3.13640833e-02f, -1.46896709e-02f, +6.15191925e-03f, -2.11592438e-03f, +5.14633663e-04f, -5.12613697e-05f}, // phase 10 (mu = 10/64)
    {-3.08798801e-04f, +1.52511639e-03f, -4.85512149e-03f, +1.22355316e-02f, -2.68698987e-02f, +5.58504313e-02f, -1.28126159e-01f, +9.50367033e-01f, +1.89315572e-01f, -7.24844411e-02f, +3.45974155e-02f, -1.62221827e-02f, +6.80967234e-03f, -2.35135783e-03f, +5.76188613e-04f, -5.90078380e-05f}, // phase 11 (mu = 11/64)
    {-3.23522050e-04f, +1.61430053e-03f, -5.16354851e-03f, +1.30493063e-02f, -2.87015494e-02f, +5.96608706e-02f, -1.36321828e-01f, +9.41107869e-01f, +2.08855242e-01f, -7.92940930e-02f, +3.78161855e-02f, -1.77508984e-02f, +7.46873626e-03f, -2.58897850e-03f, +6.39118545e-04f, -6.72281749e-05f}, // phase 12 (mu = 12/64)
    {-3.36212630e-04f, +1.69520115e-03f, -5.44842798e-03f, +1.38081787e-02f, -3.04184649e-02f, +6.32352233e-02f, -1.43930733e-01f, +9.31107223e-01f, +2.28691831e-01f, -8.60704258e-02f, +4.10117432e-02f, -1.92716438e-02f, +8.12731218e-03f, -2.82815401e-03f, +7.03271537e-04f, -7.59131071e-05f}, // phase 13 (mu = 13/64)
    {-3.46934627e-04f, +1.76789844e-03f, -5.70969610e-03f, +1.45115545e-02f, -3.20188701e-02f, +6.65700585e-02f, -1.50953978e-01f, +9.20380592e-01f, +2.48801395e-01f, -9.27959308e-02f, +4.41753268e-02f, -2.07801629e-02f, +8.78355000e-03f, -3.06822429e-03f, +7.68484315e-04f, -8.50503784e-05f}, // phase 14 (mu = 14/64)
    {-3.55756347e-04f, +1.83249521e-03f, -5.94735937e-03f, +1.51590034e-02f, -3.35013270e-02f, +6.96625784e-02f, -1.57393709e-01f, +9.08944726e-01f, +2.69159287e-01f, -9.94528458e-02f, +4.72980477e-02f, -2.22721305e-02f, +9.43555497e-03f, -3.30850389e-03f, +8.34582373e-04f, -9.46246000e-05f}, // phase 15 (mu = 15/64)
    {-3.62749939e-04f, +1.88911578e-03f, -6.16149092e-03f, +1.57502554e-02f, -3.48647423e-02f, +7.25106597e-02f, -1.63253069e-01f, +8.96817386e-01f, +2.89740145e-01f, -1.06023118e-01f, +5.03709279e-02f, -2.37431638e-02f, +1.00813909e-02f, -3.54828313e-03f, +9.01380146e-04f, -1.04617226e-04f}, // phase 16 (mu = 16/64)
    {-3.67990928e-04f, +1.93790451e-03f, -6.35222765e-03f, +1.62852015e-02f, -3.61083485e-02f, +7.51128048e-02f, -1.68536186e-01f, +8.84017229e-01f, +3.10518056e-01f, -1.12488478e-01f, +5.33849262e-02f, -2.51888260e-02f, +1.07190823e-02f, -3.78682860e-03f, +9.68681183e-04f, -1.15006398e-04f}, // phase 17 (mu = 17/64)
    {-3.71557748e-04f, +1.97902508e-03f, -6.51976978e-03f, +1.67638846e-02f, -3.72317061e-02f, +7.74681345e-02f, -1.73248187e-01f, +8.70564222e-01f, +3.31466377e-01f, -1.18830480e-01f, +5.63309416e-02f, -2.66046431e-02f, +1.13466233e-02f, -4.02338570e-03f, +1.03627844e-03f, -1.25766936e-04f}, // phase 18 (mu = 18/64)
    {-3.73531366e-04f, +2.01265910e-03f, -6.66437857e-03f, +1.71864964e-02f, -3.82346846e-02f, +7.95763955e-02f, -1.77395150e-01f, +8.56479049e-01f, +3.52558047e-01f, -1.25030518e-01f, +5.91998510e-02f, -2.79861167e-02f, +1.19619789e-02f, -4.25717933e-03f, +1.10395439e-03f, -1.36870221e-04f}, // phase 19 (mu = 19/64)
    {-3.73994757e-04f, +2.03900412e-03f, -6.78637065e-03f, +1.75533816e-02f, -3.91174890e-02f, +8.14379528e-02f, -1.80984035e-01f, +8.41783285e-01f, +3.73765439e-01f, -1.31069869e-01f, +6.19825236e-02f, -2.93287318e-02f, +1.25630945e-02f, -4.48741671e-03f, +1.17148180e-03f, -1.48284191e-04f}, // phase 20 (mu = 20/64)
    {-3.73032584e-04f, +2.05827388e-03f, -6.88611995e-03f, +1.78650208e-02f, -3.98806073e-02f, +8.30537528e-02f, -1.84022754e-01f, +8.26499581e-01f, +3.95060480e-01f, -1.36929721e-01f, +6.46698549e-02f, -3.06279697e-02f, +1.31478934e-02f, -4.71328897e-03f, +1.23862363e-03f, -1.59973293e-04f}, // phase 21 (mu = 21/64)
    {-3.70730704e-04f, +2.07069609e-03f, -6.96405070e-03f, +1.81220323e-02f, -4.05248404e-02f, +8.44253078e-02f, -1.86520085e-01f, +8.10651243e-01f, +4.16414678e-01f, -1.42591253e-01f, +6.72527626e-02f, -3.18793170e-02f, +1.37142930e-02f, -4.93397191e-03f, +1.30513392e-03f, -1.71898457e-04f}, // phase 22 (mu = 22/64)
    {-3.67175875e-04f, +2.07651104e-03f, -7.02063739e-03f, +1.83251686e-02f, -4.10512760e-02f, +8.55547115e-02f, -1.88485608e-01f, +7.94262409e-01f, +4.37799215e-01f, -1.48035616e-01f, +6.97222650e-02f, -3.30782831e-02f, +1.42601999e-02f, -5.14863059e-03f, +1.37075793e-03f, -1.84017088e-04f}, // phase 23 (mu = 23/64)
    {-3.62455292e-04f, +2.07597087e-03f, -7.05640204e-03f, +1.84753072e-02f, -4.14612778e-02f, +8.64446014e-02f, -1.89929754e-01f, +7.77357996e-01f, +4.59184945e-01f, -1.53244019e-01f, +7.20694289e-02f, -3.42204161e-02f, +1.47835230e-02f, -5.35641843e-03f, +1.43523293e-03f, -1.96283087e-04f}, // phase 24 (mu = 24/64)
    {-3.56656208e-04f, +2.06933799e-03f, -7.07190856e-03f, +1.85734443e-02f, -4.17564809e-02f, +8.70981365e-02f, -1.90863729e-01f, +7.59963632e-01f, +4.80542451e-01f, -1.58197731e-01f, +7.42854699e-02f, -3.53013016e-02f, +1.52821774e-02f, -5.55648236e-03f, +1.49828859e-03f, -2.08646874e-04f}, // phase 25 (mu = 25/64)
    {-3.49865702e-04f, +2.05688435e-03f, -7.06776278e-03f, +1.86206978e-02f, -4.19387855e-02f, +8.75189826e-02f, -1.91299468e-01f, +7.42105484e-01f, +5.01842141e-01f, -1.62878156e-01f, +7.63617232e-02f, -3.63165922e-02f, +1.57540888e-02f, -5.74796321e-03f, +1.55964796e-03f, -2.21055423e-04f}, // phase 26 (mu = 26/64)
    {-3.42170213e-04f, +2.03888956e-03f, -7.04460777e-03f, +1.86182875e-02f, -4.20103408e-02f, +8.77113119e-02f, -1.91249654e-01f, +7.23810434e-01f, +5.23054242e-01f, -1.67266846e-01f, +7.82896876e-02f, -3.72620076e-02f, +1.61972027e-02f, -5.92999905e-03f, +1.61902781e-03f, -2.33452360e-04f}, // phase 27 (mu = 27/64)
    {-3.33655247e-04f, +2.01564003e-03f, -7.00312201e-03f, +1.85675398e-02f, -4.19735238e-02f, +8.76797512e-02f, -1.90727606e-01f, +7.05105841e-01f, +5.44148922e-01f, -1.71345592e-01f, +8.00610632e-02f, -3.81333567e-02f, +1.66094881e-02f, -6.10172795e-03f, +1.67613954e-03f, -2.45777948e-04f}, // phase 28 (mu = 28/64)
    {-3.24405177e-04f, +1.98742747e-03f, -6.94401469e-03f, +1.84698775e-02f, -4.18309569e-02f, +8.74293745e-02f, -1.89747304e-01f, +6.86019540e-01f, +5.65096259e-01f, -1.75096363e-01f, +8.16677511e-02f, -3.89265455e-02f, +1.69889424e-02f, -6.26229076e-03f, +1.73068990e-03f, -2.57969339e-04f}, // phase 29 (mu = 29/64)
    {-3.14502831e-04f, +1.95454829e-03f, -6.86802482e-03f, +1.83268134e-02f, -4.15854603e-02f, +8.69657025e-02f, -1.88323349e-01f, +6.66579902e-01f, +5.85866332e-01f, -1.78501487e-01f, +8.31018984e-02f, -3.96375991e-02f, +1.73336081e-02f, -6.41083159e-03f, +1.78238214e-03f, -2.69960467e-04f}, // phase 30 (mu = 30/64)
    {-3.04029236e-04f, +1.91730203e-03f, -6.77591562e-03f, +1.81399453e-02f, -4.12400663e-02f, +8.62946436e-02f, -1.86470866e-01f, +6.46815598e-01f, +6.06429398e-01f, -1.81543544e-01f, +8.43559131e-02f, -4.02626544e-02f, +1.76415667e-02f, -6.54650480e-03f, +1.83091615e-03f, -2.81682442e-04f}, // phase 31 (mu = 31/64)
    {-2.93063495e-04f, +1.87599042e-03f, -6.66847359e-03f, +1.79109480e-02f, -4.07979973e-02f, +8.54224935e-02f, -1.84205547e-01f, +6.26755655e-01f, +6.26755655e-01f, -1.84205547e-01f, +8.54224935e-02f, -4.07979973e-02f, +1.79109480e-02f, -6.66847359e-03f, +1.87599042e-03f, -2.93063495e-04f}, // phase 32 (mu = 32/64)
    {-2.81682442e-04f, +1.83091615e-03f, -6.54650480e-03f, +1.76415667e-02f, -4.02626544e-02f, +8.43559131e-02f, -1.81543544e-01f, +6.06429398e-01f, +6.46815598e-01f, -1.86470866e-01f, +8.62946436e-02f, -4.12400663e-02f, +1.81399453e-02f, -6.77591562e-03f, +1.91730203e-03f, -3.04029236e-04f}, // phase 33 (mu = 33/64)
    {-2.69960467e-04f, +1.78238214e-03f, -6.41083159e-03f, +1.73336081e-02f, -3.96375991e-02f, +8.31018984e-02f, -1.78501487e-01f, +5.85866332e-01f, +6.66579902e-01f, -1.88323349e-01f, +8.69657025e-02f, -4.15854603e-02f, +1.83268134e-02f, -6.86802482e-03f, +1.95454829e-03f, -3.14502831e-04f}, // phase 34 (mu = 34/64)
    {-2.57969339e-04f, +1.73068990e-03f, -6.26229076e-03f, +1.69889424e-02f, -3.89265455e-02f, +8.16677511e-02f, -1.75096363e-01f, +5.65096259e-01f, +6.86019540e-01f, -1.89747304e-01f, +8.74293745e-02f, -4.18309569e-02f, +1.84698775e-02f, -6.94401469e-03f, +1.98742747e-03f, -3.24405177e-04f}, // phase 35 (mu = 35/64)
    {-2.45777948e-04f, +1.67613954e-03f, -6.10172795e-03f, +1.66094881e-02f, -3.81333567e-02f, +8.00610632e-02f, -1.71345592e-01f, +5.44148922e-01f, +7.05105841e-01f, -1.90727606e-01f, +8.76797512e-02f, -4.19735238e-02f, +1.85675398e-02f, -7.00312201e-03f, +2.01564003e-03f, -3.33655247e-04f}, // phase 36 (mu = 36/64)
    {-2.33452360e-04f, +1.61902781e-03f, -5.92999905e-03f, +1.61972027e-02f, -3.72620076e-02f, +7.82896876e-02f, -1.67266846e-01f, +5.23054242e-01f, +7.23810434e-01f, -1.91249654e-01f, +8.77113119e-02f, -4.20103408e-02f, +1.86182875e-02f, -7.04460777e-03f, +2.03888956e-03f, -3.42170213e-04f}, // phase 37 (mu = 37/64)
    {-2.21055423e-04f, +1.55964796e-03f, -5.74796321e-03f, +1.57540888e-02f, -3.63165922e-02f, +7.63617232e-02f, -1.62878156e-01f, +5.01842141e-01f, +7.42105484e-01f, -1.91299468e-01f, +8.75189826e-02f, -4.19387855e-02f, +1.86206978e-02f, -7.06776278e-03f, +2.05688435e-03f, -3.49865702e-04f}, // phase 38 (mu = 38/64)
    {-2.08646874e-04f, +1.49828859e-03f, -5.55648236e-03f, +1.52821774e-02f, -3.53013016e-02f, +7.42854699e-02f, -1.58197731e-01f, +4.80542451e-01f, +7.59963632e-01f, -1.90863729e-01f, +8.70981365e-02f, -4.17564809e-02f, +1.85734443e-02f, -7.07190856e-03f, +2.06933799e-03f, -3.56656208e-04f}, // phase 39 (mu = 39/64)
    {-1.96283087e-04f, +1.43523293e-03f, -5.35641843e-03f, +1.47835230e-02f, -3.42204161e-02f, +7.20694289e-02f, -1.53244019e-01f, +4.59184945e-01f, +7.77357996e-01f, -1.89929754e-01f, +8.64446014e-02f, -4.14612778e-02f, +1.84753072e-02f, -7.05640204e-03f, +2.07597087e-03f, -3.62455292e-04f}, // phase 40 (mu = 40/64)
    {-1.84017088e-04f, +1.37075793e-03f, -5.14863059e-03f, +1.42601999e-02f, -3.30782831e-02f, +6.97222650e-02f, -1.48035616e-01f, +4.37799215e-01f, +7.94262409e-01f, -1.88485608e-01f, +8.55547115e-02f, -4.10512760e-02f, +1.83251686e-02f, -7.02063739e-03f, +2.07651104e-03f, -3.67175875e-04f}, // phase 41 (mu = 41/64)
    {-1.71898457e-04f, +1.30513392e-03f, -4.93397191e-03f, +1.37142930e-02f, -3.18793170e-02f, +6.72527626e-02f, -1.42591253e-01f, +4.16414678e-01f, +8.10651243e-01f, -1.86520085e-01f, +8.44253078e-02f, -4.05248404e-02f, +1.81220323e-02f, -6.96405070e-03f, +2.07069609e-03f, -3.70730704e-04f}, // phase 42 (mu = 42/64)
    {-1.59973293e-04f, +1.23862363e-03f, -4.71328897e-03f, +1.31478934e-02f, -3.06279697e-02f, +6.46698549e-02f, -1.36929721e-01f, +3.95060480e-01f, +8.26499581e-01f, -1.84022754e-01f, +8.30537528e-02f, -3.98806073e-02f, +1.78650208e-02f, -6.88611995e-03f, +2.05827388e-03f, -3.73032584e-04f}, // phase 43 (mu = 43/64)
    {-1.48284191e-04f, +1.17148180e-03f, -4.48741671e-03f, +1.25630945e-02f, -2.93287318e-02f, +6.19825236e-02f, -1.31069869e-01f, +3.73765439e-01f, +8.41783285e-01f, -1.80984035e-01f, +8.14379528e-02f, -3.91174890e-02f, +1.75533816e-02f, -6.78637065e-03f, +2.03900412e-03f, -3.73994757e-04f}, // phase 44 (mu = 44/64)
    {-1.36870221e-04f, +1.10395439e-03f, -4.25717933e-03f, +1.19619789e-02f, -2.79861167e-02f, +5.91998510e-02f, -1.25030518e-01f, +3.52558047e-01f, +8.56479049e-01f, -1.77395150e-01f, +7.95763955e-02f, -3.82346846e-02f, +1.71864964e-02f, -6.66437857e-03f, +2.01265910e-03f, -3.73531366e-04f}, // phase 45 (mu = 45/64)
    {-1.25766936e-04f, +1.03627844e-03f, -4.02338570e-03f, +1.13466233e-02f, -2.66046431e-02f, +5.63309416e-02f, -1.18830480e-01f, +3.31466377e-01f, +8.70564222e-01f, -1.73248187e-01f, +7.74681345e-02f, -3.72317061e-02f, +1.67638846e-02f, -6.51976978e-03f, +1.97902508e-03f, -3.71557748e-04f}, // phase 46 (mu = 46/64)
    {-1.15006398e-04f, +9.68681183e-04f, -3.78682860e-03f, +1.07190823e-02f, -2.51888260e-02f, +5.33849262e-02f, -1.12488478e-01f, +3.10518056e-01f, +8.84017229e-01f, -1.68536186e-01f, +7.51128048e-02f, -3.61083485e-02f, +1.62852015e-02f, -6.35222765e-03f, +1.93790451e-03f, -3.67990928e-04f}, // phase 47 (mu = 47/64)
    {-1.04617226e-04f, +9.01380146e-04f, -3.54828313e-03f, +1.00813909e-02f, -2.37431638e-02f, +5.03709279e-02f, -1.06023118e-01f, +2.89740145e-01f, +8.96817386e-01f, -1.63253069e-01f, +7.25106597e-02f, -3.48647423e-02f, +1.57502554e-02f, -6.16149092e-03f, +1.88911578e-03f, -3.62749939e-04f}, // phase 48 (mu = 48/64)
    {-9.46246000e-05f, +8.34582373e-04f, -3.30850389e-03f, +9.43555497e-03f, -2.22721305e-02f, +4.72980477e-02f, -9.94528458e-02f, +2.69159287e-01f, +9.08944726e-01f, -1.57393709e-01f, +6.96625784e-02f, -3.35013270e-02f, +1.51590034e-02f, -5.94735937e-03f, +1.83249521e-03f, -3.55756347e-04f}, // phase 49 (mu = 49/64)
    {-8.50503784e-05f, +7.68484315e-04f, -3.06822429e-03f, +8.78355000e-03f, -2.07801629e-02f, +4.41753268e-02f, -9.27959308e-02f, +2.48801395e-01f, +9.20380592e-01f, -1.50953978e-01f, +6.65700585e-02f, -3.20188701e-02f, +1.45115545e-02f, -5.70969610e-03f, +1.76789844e-03f, -3.46934627e-04f}, // phase 50 (mu = 50/64)
    {-7.59131071e-05f, +7.03271537e-04f, -2.82815401e-03f, +8.12731218e-03f, -1.92716438e-02f, +4.10117432e-02f, -8.60704258e-02f, +2.28691831e-01f, +9.31107223e-01f, -1.43930733e-01f, +6.32352233e-02f, -3.04184649e-02f, +1.38081787e-02f, -5.44842798e-03f, +1.69520115e-03f, -3.36212630e-04f}, // phase 51 (mu = 51/64)
    {-6.72281749e-05f, +6.39118545e-04f, -2.58897850e-03f, +7.46873626e-03f, -1.77508984e-02f, +3.78161855e-02f, -7.92940930e-02f, +2.08855242e-01f, +9.41107869e-01f, -1.36321828e-01f, +5.96608706e-02f, -2.87015494e-02f, +1.30493063e-02f, -5.16354851e-03f, +1.61430053e-03f, -3.23522050e-04f}, // phase 52 (mu = 52/64)
    {-5.90078380e-05f, +5.76188613e-04f, -2.35135783e-03f, +6.80967234e-03f, -1.62221827e-02f, +3.45974155e-02f, -7.24844411e-02f, +1.89315572e-01f, +9.50367033e-01f, -1.28126159e-01f, +5.58504313e-02f, -2.68698987e-02f, +1.22355316e-02f, -4.85512149e-03f, +1.52511639e-03f, -3.08798801e-04f}, // phase 53 (mu = 53/64)
    {-5.12613697e-05f, +5.14633663e-04f, -2.11592438e-03f, +6.15191925e-03f, -1.46896709e-02f, +3.13640833e-02f, -6.56586364e-02f, +1.70095995e-01f, +9.58870232e-01f, -1.19343676e-01f, +5.18080033e-02f, -2.49256250e-02f, +1.13676162e-02f, -4.52328008e-03f, +1.42759201e-03f, -2.91983539e-04f}, // phase 54 (mu = 54/64)
    {-4.39951546e-05f, +4.54594148e-04f, -1.88328268e-03f, +5.49722370e-03f, -1.31574506e-02f, +2.81246677e-02f, -5.88334873e-02f, +1.51218936e-01f, +9.66604114e-01f, -1.09975383e-01f, +4.75383438e-02f, -2.28711907e-02f, +1.04464898e-02f, -4.16823104e-03f, +1.32169528e-03f, -2.73022131e-04f}, // phase 55 (mu = 55/64)
    {-3.72128088e-05f, +3.96199175e-04f, -1.65400840e-03f, +4.84727370e-03f, -1.16295088e-02f, +2.48874929e-02f, -5.20254299e-02f, +1.32705942e-01f, +9.73556578e-01f, -1.00023352e-01f, +4.30468805e-02f, -2.07093973e-02f, +9.47325118e-03f, -3.79025401e-03f, +1.20741990e-03f, -2.51866062e-04f}, // phase 56 (mu = 56/64)
    {-3.09153111e-05f, +3.39566352e-04f, -1.42864732e-03f, +4.20369860e-03f, -1.01097273e-02f, +2.16606874e-02f, -4.52504791e-02f, +1.14577726e-01f, +9.79716778e-01f, -8.94907415e-02f, +3.83397005e-02f, -1.84433982e-02f, +8.44917353e-03f, -3.38970567e-03f, +1.08478637e-03f, -2.28472913e-04f}, // phase 57 (mu = 57/64)
    {-2.51011297e-05f, +2.84801907e-04f, -1.20771455e-03f, +3.56806233e-03f, -8.60187225e-03f, +1.84521824e-02f, -3.85242142e-02f, +9.68541056e-02f, +9.85074937e-01f, -7.83817843e-02f, +3.34235653e-02f, -1.60766877e-02f, +7.37569900e-03f, -2.96701747e-03f, +9.53842304e-04f, -2.02806768e-04f}, // phase 58 (mu = 58/64)
    {-1.97663721e-05f, +2.32000850e-04f, -9.91694280e-04f, +2.94186431e-03f, -7.10959127e-03f, +1.52696865e-02f, -3.18617523e-02f, +7.95539916e-02f, +9.89622712e-01f, -6.67018220e-02f, +2.83058882e-02f, -1.36131020e-02f, +6.25444390e-03f, -2.52269953e-03f, +8.14664003e-04f, -1.74838744e-04f}, // phase 59 (mu = 59/64)
    {-1.49049147e-05f, +1.81246971e-04f, -7.81039125e-04f, +2.32653529e-03f, -5.63639915e-03f, +1.21206734e-02f, -2.52777170e-02f, +6.26953319e-02f, +9.93352950e-01f, -5.44572733e-02f, +2.29947548e-02f, -1.10568209e-02f, +5.08719590e-03f, -2.05733976e-03f, +6.67356711e-04f, -1.44547332e-04f}, // phase 60 (mu = 60/64)
    {-1.05085546e-05f, +1.32613146e-04f, -5.76169754e-04f, +1.72343454e-03f, -4.18567751e-03f, +9.01237037e-03f, -1.87862236e-02f, +4.62951139e-02f, +9.96259749e-01f, -4.16556597e-02f, +1.74988993e-02f, -8.41235928e-03f, +3.87591450e-03f, -1.57160452e-03f, +5.12055587e-04f, -1.11918824e-04f}, // phase 61 (mu = 61/64)
    {-6.56715974e-06f, +8.61614099e-05f, -3.77474702e-04f, +1.13384926e-03f, -2.76066712e-03f, +5.95174357e-03f, -1.24008488e-02f, +3.03693358e-02f, +9.98338461e-01f, -2.83055957e-02f, +1.18277026e-02f, -5.68456529e-03f, +2.62272870e-03f, -1.06623978e-03f, +3.48926202e-04f, -7.69478138e-05f}, // phase 62 (mu = 62/64)
    {-3.06882043e-06f, +4.19432909e-05f, -1.85310128e-04f, +5.58992149e-04f, -1.36446045e-03f, +2.94548413e-03f, -6.13462273e-03f, +1.49329808e-02f, +9.99585867e-01f, -1.44167822e-02f, +5.99118555e-03f, -2.87861377e-03f, +1.32993609e-03f, -5.42070367e-04f, +1.78165006e-04f, -3.96374744e-05f}, // phase 63 (mu = 63/64)
    { 0.0f,  0.0f,  0.0f,  0.0f,  0.0f,  0.0f,  0.0f,  0.0f, +1.00000000e+00f,  0.0f,  0.0f,  0.0f,  0.0f,  0.0f,  0.0f,  0.0f}, // phase 64 (mu = 64/64)
};
} // namespace

// Keep the 16-tap polyphase FIR hot path fast even under Debug (-O0) builds so
// 96 MHz F411 never exceeds its 1 ms I2S DMA budget during ASRC playback.
#if defined(__GNUC__) && !defined(__clang__)
#define ASRC_HOT_FN __attribute__((optimize("O2")))
#else
#define ASRC_HOT_FN
#endif

ASRC_HOT_FN float interpolate(const float (&ring)[HistorySize], size_t writeIdx,
                              float mu) {
  if (mu <= 0.0f) {
    return ring[(writeIdx - CenterTapOffset) & HistoryMask];
  }
  if (mu >= 1.0f) {
    return ring[(writeIdx - CenterTapOffset + 1U) & HistoryMask];
  }

  const float pos = mu * static_cast<float>(FirPhases);
  size_t phaseIdx = static_cast<size_t>(pos);
  if (phaseIdx >= FirPhases) {
    phaseIdx = FirPhases - 1U;
  }
  const float frac = pos - static_cast<float>(phaseIdx);

  const float *c0 = FirTable[phaseIdx];
  const float *c1 = FirTable[phaseIdx + 1U];
  const size_t base = (writeIdx - TapCount) & HistoryMask;
  const size_t firstLen = HistorySize - base;

  float acc0 = 0.0f;
  float acc1 = 0.0f;
  const float *src = &ring[base];
  size_t k = 0U;
  for (; k < firstLen; ++k) {
    const float sample = *src++;
    acc0 += sample * c0[k];
    acc1 += sample * c1[k];
  }
  src = ring;
  for (; k < TapCount; ++k) {
    const float sample = *src++;
    acc0 += sample * c0[k];
    acc1 += sample * c1[k];
  }
  return acc0 + frac * (acc1 - acc0);
}

ASRC_HOT_FN void interpolateStereo(const float (&ringL)[HistorySize],
                                   const float (&ringR)[HistorySize],
                                   size_t writeIdx, float mu, float &outL,
                                   float &outR) {
  if (mu <= 0.0f) {
    const size_t idx = (writeIdx - CenterTapOffset) & HistoryMask;
    outL = ringL[idx];
    outR = ringR[idx];
    return;
  }
  if (mu >= 1.0f) {
    const size_t idx = (writeIdx - CenterTapOffset + 1U) & HistoryMask;
    outL = ringL[idx];
    outR = ringR[idx];
    return;
  }

  const float pos = mu * static_cast<float>(FirPhases);
  size_t phaseIdx = static_cast<size_t>(pos);
  if (phaseIdx >= FirPhases) {
    phaseIdx = FirPhases - 1U;
  }
  const float frac = pos - static_cast<float>(phaseIdx);

  const float *c0 = FirTable[phaseIdx];
  const float *c1 = FirTable[phaseIdx + 1U];
  const size_t base = (writeIdx - TapCount) & HistoryMask;
  const size_t firstLen = HistorySize - base;

  float accL0 = 0.0f;
  float accL1 = 0.0f;
  float accR0 = 0.0f;
  float accR1 = 0.0f;

  const float *srcL = &ringL[base];
  const float *srcR = &ringR[base];
  size_t k = 0U;
  for (; k < firstLen; ++k) {
    const float w0 = c0[k];
    const float w1 = c1[k];
    const float l = *srcL++;
    const float r = *srcR++;
    accL0 += l * w0;
    accL1 += l * w1;
    accR0 += r * w0;
    accR1 += r * w1;
  }
  srcL = ringL;
  srcR = ringR;
  for (; k < TapCount; ++k) {
    const float w0 = c0[k];
    const float w1 = c1[k];
    const float l = *srcL++;
    const float r = *srcR++;
    accL0 += l * w0;
    accL1 += l * w1;
    accR0 += r * w0;
    accR1 += r * w1;
  }

  outL = accL0 + frac * (accL1 - accL0);
  outR = accR0 + frac * (accR1 - accR0);
}
} // namespace Kernel

void Controller::onUsbRxPacket() {
  usbRxPackets_.fetch_add(1U, std::memory_order_relaxed);
}

void Controller::onUsbFbAck() {
  usbFbAckPackets_.fetch_add(1U, std::memory_order_relaxed);
}

void Controller::onUsbFbIncomplete() {
  usbFbIncPackets_.fetch_add(1U, std::memory_order_relaxed);
}

void Controller::onUsbIsoOutIncomplete() {
  usbIsoOutIncPackets_.fetch_add(1U, std::memory_order_relaxed);
}

void Controller::requestReset() {
  usbRxPackets_.store(0U, std::memory_order_relaxed);
  usbFbAckPackets_.store(0U, std::memory_order_relaxed);
  usbFbIncPackets_.store(0U, std::memory_order_relaxed);
  usbIsoOutIncPackets_.store(0U, std::memory_order_relaxed);
  modeMirror_.store(static_cast<uint8_t>(SyncMode::Detecting),
                    std::memory_order_release);
  resetSeq_.fetch_add(1U, std::memory_order_release);
}

void Controller::syncResetIfRequested() {
  const uint32_t seq = resetSeq_.load(std::memory_order_acquire);
  if (seq != lastResetSeq_) {
    lastResetSeq_ = seq;
    clearInternalState();
  }
}

void Controller::clearInternalState() {
  mode_ = SyncMode::Detecting;
  modeMirror_.store(static_cast<uint8_t>(mode_), std::memory_order_relaxed);
  driftExceedMs_ = 0U;
  driftWindowMs_ = 0U;
  driftWindowStartAbsErr_ = 0;
  phase_ = 0.0f;
  ratio_ = 1.0f;
  integrator_ = 0.0f;
  histWr_ = 0U;
  std::memset(histL_, 0, sizeof(histL_));
  std::memset(histR_, 0, sizeof(histR_));
  wasStreamingAudio_ = false;
  fadeOutRemaining_ = 0U;
  resumeFadeRemaining_ = 0U;
  lastOutL_ = 0;
  lastOutR_ = 0;
}

void Controller::onUnderrunPause() {
  wasStreamingAudio_ = false;
  // Preserve detected SyncMode (e.g. FeedbackLocked or AsrcNoFbPoll), but
  // clear FIR history and reset PI/drift state so resuming after a pause does
  // not replay stale samples or suffer integrator windup.
  driftExceedMs_ = 0U;
  driftWindowMs_ = 0U;
  driftWindowStartAbsErr_ = 0;
  phase_ = 0.0f;
  ratio_ = 1.0f;
  integrator_ = 0.0f;
  histWr_ = 0U;
  std::memset(histL_, 0, sizeof(histL_));
  std::memset(histR_, 0, sizeof(histR_));
  fadeOutRemaining_ =
      (lastOutL_ != 0 || lastOutR_ != 0) ? PauseFadeFrames : 0U;
  resumeFadeRemaining_ = PauseFadeFrames;
}

void Controller::renderFadeOutTail(int16_t *outInterleaved,
                                   uint32_t numFrames) {
  if (fadeOutRemaining_ == 0U) {
    std::memset(outInterleaved, 0,
                static_cast<size_t>(numFrames) * 2U * sizeof(int16_t));
    return;
  }

  constexpr float InvFadeFrames{1.0f / static_cast<float>(PauseFadeFrames)};
  const float startL = static_cast<float>(lastOutL_);
  const float startR = static_cast<float>(lastOutR_);

  for (uint32_t f = 0U; f < numFrames; ++f) {
    if (fadeOutRemaining_ > 0U) {
      --fadeOutRemaining_;
      const float gain = static_cast<float>(fadeOutRemaining_) * InvFadeFrames;
      outInterleaved[f * 2U] = floatToInt16Saturated(startL * gain);
      outInterleaved[f * 2U + 1U] = floatToInt16Saturated(startR * gain);
    } else {
      outInterleaved[f * 2U] = 0;
      outInterleaved[f * 2U + 1U] = 0;
    }
  }

  if (fadeOutRemaining_ == 0U) {
    lastOutL_ = 0;
    lastOutR_ = 0;
  }
}

void Controller::applyResumeFadeIn(int16_t *outInterleaved,
                                   uint32_t numFrames) {
  constexpr float InvFadeFrames{1.0f / static_cast<float>(PauseFadeFrames)};

  for (uint32_t f = 0U; f < numFrames && resumeFadeRemaining_ > 0U; ++f) {
    const uint32_t elapsed = PauseFadeFrames - resumeFadeRemaining_;
    const float gain = static_cast<float>(elapsed) * InvFadeFrames;
    outInterleaved[f * 2U] = floatToInt16Saturated(
        static_cast<float>(outInterleaved[f * 2U]) * gain);
    outInterleaved[f * 2U + 1U] = floatToInt16Saturated(
        static_cast<float>(outInterleaved[f * 2U + 1U]) * gain);
    --resumeFadeRemaining_;
  }
}

void Controller::updateMode(uint32_t rxPkts, uint32_t fbAcks,
                            int32_t errFrames) {
  switch (mode_) {
  case SyncMode::Detecting:
    if (fbAcks >= FbLockMinAcks) {
      mode_ = SyncMode::FeedbackLocked;
      driftExceedMs_ = 0U;
      driftWindowMs_ = 0U;
      driftWindowStartAbsErr_ = 0;
    } else if (rxPkts >= NoFbPollDetectPackets && fbAcks == 0U) {
      // Stage 1 detection: host never polled Feedback EP 0x81.
      mode_ = SyncMode::AsrcNoFbPoll;
      phase_ = 0.0f;
      ratio_ = 1.0f;
      integrator_ = 0.0f;
    }
    break;

  case SyncMode::FeedbackLocked: {
    // Stage 2 fallback: host polled Feedback EP, but ring buffer is drifting
    // persistently and NOT converging back toward target despite Feedback trim.
    const int32_t absErr = (errFrames >= 0) ? errFrames : -errFrames;
    if (absErr > DriftTriggerFrames) {
      if (driftWindowMs_ == 0U && driftExceedMs_ == 0U) {
        driftWindowStartAbsErr_ = absErr;
      }
      ++driftWindowMs_;
      if (driftWindowMs_ >= DriftWindowMs) {
        // Compliant Feedback hosts pull back at ~25 frames / 100 ms; require
        // non-convergence across 4 consecutive 100 ms windows before switching.
        const bool isConverging =
            (absErr + DriftRecoveryMarginFrames) < driftWindowStartAbsErr_;
        driftWindowMs_ = 0U;
        driftWindowStartAbsErr_ = absErr;

        if (isConverging) {
          driftExceedMs_ = 0U;
        } else {
          driftExceedMs_ += DriftWindowMs;
          if (driftExceedMs_ >= DriftTriggerMs) {
            mode_ = SyncMode::AsrcFbIgnored;
            phase_ = 0.0f;
            ratio_ = 1.0f;
            integrator_ = 0.0f;
          }
        }
      }
    } else {
      driftWindowMs_ = 0U;
      driftWindowStartAbsErr_ = 0;
      driftExceedMs_ = 0U;
    }
    break;
  }

  case SyncMode::AsrcNoFbPoll:
  case SyncMode::AsrcFbIgnored:
    // Stay in ASRC mode until stream stop / USB reset / LinkSync reset.
    break;
  }

  modeMirror_.store(static_cast<uint8_t>(mode_), std::memory_order_relaxed);
}

void Controller::updatePiRatio(int32_t errFrames) {
  const float err = static_cast<float>(errFrames);

  float pTerm = PiKp * err;
  if (pTerm > ProportionalClamp) {
    pTerm = ProportionalClamp;
  } else if (pTerm < -ProportionalClamp) {
    pTerm = -ProportionalClamp;
  }

  integrator_ += PiKiPerBlock * err;
  if (integrator_ > IntegratorClamp) {
    integrator_ = IntegratorClamp;
  } else if (integrator_ < -IntegratorClamp) {
    integrator_ = -IntegratorClamp;
  }

  float nextRatio = 1.0f + pTerm + integrator_;
  if (nextRatio > RatioMax) {
    nextRatio = RatioMax;
  } else if (nextRatio < RatioMin) {
    nextRatio = RatioMin;
  }
  ratio_ = nextRatio;
}

void Controller::pushHistoryFrame(int16_t left, int16_t right) {
  const size_t idx = histWr_ & Kernel::HistoryMask;
  histL_[idx] = static_cast<float>(left);
  histR_[idx] = static_cast<float>(right);
  ++histWr_;
}

int16_t Controller::floatToInt16Saturated(float sample) {
  // Round to nearest integer without calling slow libm roundf().
  const float rounded = (sample >= 0.0f) ? (sample + 0.5f) : (sample - 0.5f);
  if (rounded >= 32767.0f) {
    return 32767;
  }
  if (rounded <= -32768.0f) {
    return -32768;
  }
  return static_cast<int16_t>(rounded);
}

void Controller::updateDebug(uint32_t rxPkts, uint32_t fbAcks, uint32_t fbIncs,
                             uint32_t outIncs, int32_t availFrames,
                             int32_t errFrames, uint32_t overruns,
                             uint32_t underruns) {
  gAsrcDbg.mode = static_cast<uint8_t>(mode_);
  gAsrcDbg.asrcActive =
      (mode_ == SyncMode::AsrcNoFbPoll || mode_ == SyncMode::AsrcFbIgnored)
          ? 1U
          : 0U;
  gAsrcDbg.rxPacketCnt = rxPkts;
  gAsrcDbg.fbAckCnt = fbAcks;
  gAsrcDbg.fbIncCnt = fbIncs;
  gAsrcDbg.isoOutIncCnt = outIncs;
  gAsrcDbg.driftExceedMs = driftExceedMs_;
  gAsrcDbg.bufAvailFrames = availFrames;
  gAsrcDbg.bufErrorFrames = errFrames;
  gAsrcDbg.ratioPpm = static_cast<uint32_t>(ratio_ * 1000000.0f + 0.5f);
  gAsrcDbg.overrunCnt = overruns;
  gAsrcDbg.underrunCnt = underruns;
}

} // namespace AudioResampler
